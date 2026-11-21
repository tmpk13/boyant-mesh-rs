//! The power-up configuration against scripted receivers: one that answers
//! everything, one that stays silent, one that refuses, one that answers
//! late or out of turn, one that reports another dynamic model.

mod gnss_config {
    use boyant_proto::gnss::casic::{self, Command, DynamicModel, NavxConfig, NmeaMsg};
    use boyant_proto::gnss::config::{Action, Configurator, ModelCheck, Outcome, Plan, Step};

    const TIMEOUT: u32 = Plan::BALLOON.reply_timeout_ms;

    fn frame(class: u8, id: u8, payload: &[u8]) -> Vec<u8> {
        let mut f = vec![0xBA, 0xCE];
        f.extend_from_slice(&(payload.len() as u16).to_le_bytes());
        f.extend_from_slice(&[class, id]);
        f.extend_from_slice(payload);
        f.extend_from_slice(&casic::checksum(class, id, payload).to_le_bytes());
        f
    }

    fn ack(message: (u8, u8)) -> Vec<u8> {
        frame(0x05, 0x01, &[message.0, message.1, 0, 0])
    }

    fn nak(message: (u8, u8)) -> Vec<u8> {
        frame(0x05, 0x00, &[message.0, message.1, 0, 0])
    }

    fn answer(model: u8) -> Vec<u8> {
        let navx = NavxConfig {
            mask: 0x3FEF,
            dynamic_model: model,
            fix_mode: 3,
            ..NavxConfig::default()
        };
        frame(0x06, 0x07, &navx.to_payload())
    }

    fn deliver(c: &mut Configurator, bytes: &[u8]) {
        c.on_frame(&casic::decode(bytes).unwrap());
    }

    /// The class and id of a command, and whether it is a query.
    fn message(c: &Command) -> ((u8, u8), bool) {
        let f = casic::decode(c.as_bytes()).unwrap();
        ((f.class, f.id), f.payload.is_empty())
    }

    /// A receiver that answers every command at once, as an AT6558R does.
    fn answer_everything(c: &mut Configurator, command: &Command, model: u8) {
        let (msg, query) = message(command);
        if query {
            deliver(c, &answer(model));
        }
        deliver(c, &ack(msg));
    }

    fn the_balloons_commands() -> Vec<Command> {
        vec![
            casic::cfg_msg(NmeaMsg::Gll, 0),
            casic::cfg_msg(NmeaMsg::Vtg, 0),
            casic::cfg_msg(NmeaMsg::Zda, 0),
            casic::cfg_msg(NmeaMsg::Gga, 1),
            casic::cfg_msg(NmeaMsg::Gsa, 1),
            casic::cfg_msg(NmeaMsg::Gsv, 5),
            casic::cfg_msg(NmeaMsg::Rmc, 1),
            casic::cfg_msg(NmeaMsg::Ant, 1),
            casic::cfg_rate(1000),
            casic::cfg_navx(&NavxConfig::dynamic_model_only(DynamicModel::Airborne1g)),
            casic::cfg_navx_query(),
        ]
    }

    #[test]
    fn a_receiver_that_answers_gets_the_whole_plan_once() {
        let mut c = Configurator::new(Plan::BALLOON);
        let mut sent = Vec::new();
        let mut now = 5;
        loop {
            match c.poll(now) {
                Action::Send(command) => {
                    sent.push(command);
                    answer_everything(&mut c, &command, 5);
                }
                Action::Wait { .. } => panic!("an answered command never waits"),
                Action::Done => break,
            }
            now += 40;
        }
        // The sentences to turn off first, then the rest, the rate, the
        // model, the read-back.
        assert_eq!(sent, the_balloons_commands());
        assert!(c.is_done());
        assert_eq!(c.model_check(), ModelCheck::Matches);
        assert_eq!(c.failures(), 0);
        let steps = c.steps();
        assert!(
            steps[..10]
                .iter()
                .all(|s| s.outcome == Outcome::Acked { tries: 1 })
        );
        assert_eq!(steps[10].outcome, Outcome::Answered { tries: 1, model: 5 });
        assert_eq!(steps[9].step, Step::SetModel(DynamicModel::Airborne1g));
        let report = c.report();
        assert!(report.done && report.model == ModelCheck::Matches && report.failures() == 0);
        assert_eq!(report.steps(), c.steps());
        assert_eq!(c.poll(now), Action::Done);
    }

    /// Runs `c` to the end against `receiver`, which sees each command sent
    /// and the time and answers by calling `deliver`. Time moves to each
    /// deadline when there is nothing else to do. Returns the commands sent
    /// with their times.
    fn drive(
        c: &mut Configurator,
        start: u32,
        mut receiver: impl FnMut(&mut Configurator, &Command, u32),
    ) -> Vec<(u32, Command)> {
        let mut now = start;
        let mut sent = Vec::new();
        for _ in 0..1000 {
            match c.poll(now) {
                Action::Send(command) => {
                    sent.push((now, command));
                    receiver(c, &command, now);
                }
                Action::Wait { until_ms } => {
                    assert_eq!(c.next_deadline(), Some(until_ms));
                    // Polling early changes nothing.
                    assert_eq!(c.poll(until_ms.wrapping_sub(1)), Action::Wait { until_ms });
                    now = until_ms;
                }
                Action::Done => return sent,
            }
        }
        panic!("the plan did not finish");
    }

    #[test]
    fn a_silent_command_is_sent_again_until_the_tries_run_out() {
        // The rate goes unanswered twice, then is acknowledged.
        let mut c = Configurator::new(Plan::BALLOON);
        let mut rate_sends = 0;
        let sent = drive(&mut c, 0, |c, command, _| {
            if *command == casic::cfg_rate(1000) {
                rate_sends += 1;
                if rate_sends < 3 {
                    return;
                }
            }
            answer_everything(c, command, 5);
        });
        let rate: Vec<u32> = sent
            .iter()
            .filter(|(_, cmd)| *cmd == casic::cfg_rate(1000))
            .map(|(t, _)| *t)
            .collect();
        assert_eq!(rate, [rate[0], rate[0] + TIMEOUT, rate[0] + 2 * TIMEOUT]);
        let step = c
            .steps()
            .iter()
            .find(|s| matches!(s.step, Step::NavRate { .. }))
            .unwrap();
        assert_eq!(step.outcome, Outcome::Acked { tries: 3 });
        assert_eq!(c.model_check(), ModelCheck::Matches);
    }

    #[test]
    fn a_step_that_never_answers_fails_and_the_plan_goes_on() {
        let mut c = Configurator::new(Plan::BALLOON);
        let sent = drive(&mut c, 0, |c, command, _| {
            if *command != casic::cfg_msg(NmeaMsg::Gsv, 5) {
                answer_everything(c, command, 5);
            }
        });
        let gsv = casic::cfg_msg(NmeaMsg::Gsv, 5);
        assert_eq!(sent.iter().filter(|(_, cmd)| *cmd == gsv).count(), 3);
        let step = c
            .steps()
            .iter()
            .find(|s| {
                s.step
                    == Step::Output {
                        msg: NmeaMsg::Gsv,
                        rate: 5,
                    }
            })
            .unwrap();
        assert_eq!(step.outcome, Outcome::NoReply { tries: 3 });
        assert!(step.outcome.failed());
        assert_eq!(c.failures(), 1);
        // Everything after it still went out and was answered.
        assert_eq!(c.model_check(), ModelCheck::Matches);
        assert_eq!(sent.len(), 11 + 2);
    }

    #[test]
    fn a_refused_command_is_sent_again_at_once_then_marked_refused() {
        let mut c = Configurator::new(Plan::BALLOON);
        let set = casic::cfg_navx(&NavxConfig::dynamic_model_only(DynamicModel::Airborne1g));
        let sent = drive(&mut c, 0, |c, command, _| {
            if *command == set {
                deliver(c, &nak((0x06, 0x07)));
            } else {
                answer_everything(c, command, 0);
            }
        });
        let tries: Vec<u32> = sent
            .iter()
            .filter(|(_, cmd)| *cmd == set)
            .map(|(t, _)| *t)
            .collect();
        // No waiting after a refusal: the receiver has answered.
        assert_eq!(tries.len(), 3);
        assert!(tries.iter().all(|t| *t == tries[0]));
        let step = c
            .steps()
            .iter()
            .find(|s| matches!(s.step, Step::SetModel(_)))
            .unwrap();
        assert_eq!(step.outcome, Outcome::Refused { tries: 3 });
        // The read-back still runs, and shows the model never changed.
        assert_eq!(c.model_check(), ModelCheck::Differs { reported: 0 });
    }

    #[test]
    fn only_the_reply_to_the_command_waiting_counts() {
        let mut c = Configurator::new(Plan::BALLOON);
        // Nothing sent yet: a reply is ignored.
        deliver(&mut c, &ack((0x06, 0x01)));
        assert_eq!(
            c.current_step().map(|(i, _, tries)| (i, tries)),
            Some((0, 0))
        );
        let Action::Send(first) = c.poll(0) else {
            panic!()
        };
        assert_eq!(first, casic::cfg_msg(NmeaMsg::Gll, 0));
        // Replies naming other messages, and frames that are not replies.
        deliver(&mut c, &ack((0x06, 0x04)));
        deliver(&mut c, &nak((0x06, 0x07)));
        deliver(&mut c, &answer(5));
        deliver(&mut c, &frame(0x01, 0x00, &[0; 80]));
        assert_eq!(c.poll(10), Action::Wait { until_ms: TIMEOUT });
        assert_eq!(
            c.current_step().map(|(i, _, tries)| (i, tries)),
            Some((0, 1))
        );
        // Its own reply.
        deliver(&mut c, &ack((0x06, 0x01)));
        assert_eq!(c.steps()[0].outcome, Outcome::Acked { tries: 1 });
        assert_eq!(c.poll(20), Action::Send(casic::cfg_msg(NmeaMsg::Vtg, 0)));
    }

    #[test]
    fn a_query_is_done_by_its_answer_not_its_ack() {
        let mut c = Configurator::new(Plan::BALLOON);
        let mut now = 0;
        while c.current_step().map(|(_, step, _)| step) != Some(Step::ReadModel) {
            let Action::Send(command) = c.poll(now) else {
                panic!()
            };
            answer_everything(&mut c, &command, 5);
            now += 1;
        }
        assert_eq!(c.poll(now), Action::Send(casic::cfg_navx_query()));
        deliver(&mut c, &ack((0x06, 0x07)));
        assert!(!c.is_done());
        assert_eq!(c.model_check(), ModelCheck::NotRead);
        deliver(&mut c, &answer(5));
        assert_eq!(c.model_check(), ModelCheck::Matches);
        assert_eq!(c.poll(now), Action::Done);
    }

    #[test]
    fn an_unanswered_query_leaves_the_model_unread() {
        let mut c = Configurator::new(Plan::BALLOON);
        drive(&mut c, 0, |c, command, _| {
            let (msg, query) = message(command);
            if !query {
                deliver(c, &ack(msg));
            } else {
                // Acknowledged, never answered.
                deliver(c, &ack(msg));
            }
        });
        assert_eq!(c.model_check(), ModelCheck::NotRead);
        assert_eq!(
            c.steps().last().unwrap().outcome,
            Outcome::NoReply { tries: 3 }
        );
        assert_eq!(c.failures(), 1);
    }

    #[test]
    fn the_receiver_restarting_starts_the_plan_over() {
        let mut c = Configurator::new(Plan::BALLOON);
        for now in 0..4 {
            let Action::Send(command) = c.poll(now) else {
                panic!()
            };
            answer_everything(&mut c, &command, 5);
        }
        let Action::Send(_) = c.poll(4) else { panic!() };
        c.restart(10);
        assert!(c.steps().iter().all(|s| s.outcome == Outcome::Pending));
        assert_eq!(c.waiting_until(), None);
        // The reply to the command sent before the restart never counts.
        deliver(&mut c, &ack((0x06, 0x01)));
        assert!(c.steps().iter().all(|s| s.outcome == Outcome::Pending));
        let sent = drive(&mut c, 100, |c, command, _| {
            answer_everything(c, command, 5)
        });
        assert_eq!(sent[0].0, 10 + Plan::BALLOON.boot_quiet_ms);
        let commands: Vec<Command> = sent.into_iter().map(|(_, cmd)| cmd).collect();
        assert_eq!(commands, the_balloons_commands());
        assert_eq!(c.model_check(), ModelCheck::Matches);
    }

    #[test]
    fn a_burst_of_boot_notices_starts_the_plan_once_after_the_last() {
        let quiet = Plan::BALLOON.boot_quiet_ms;
        let mut c = Configurator::new(Plan::BALLOON);
        // The receiver prints six notices 40 ms apart; the firmware polls
        // between them.
        for i in 0..6 {
            let now = 1000 + 40 * i;
            c.restart(now);
            assert_eq!(
                c.poll(now + 1),
                Action::Wait {
                    until_ms: now + quiet
                }
            );
        }
        let last = 1000 + 40 * 5;
        assert_eq!(
            c.poll(last + quiet - 1),
            Action::Wait {
                until_ms: last + quiet
            }
        );
        assert_eq!(
            c.poll(last + quiet),
            Action::Send(casic::cfg_msg(NmeaMsg::Gll, 0))
        );
        assert_eq!(
            c.current_step().map(|(i, _, tries)| (i, tries)),
            Some((0, 1))
        );
    }

    #[test]
    fn saving_comes_last_when_asked_for() {
        let plan = Plan {
            save: true,
            ..Plan::BALLOON
        };
        let mut c = Configurator::new(plan);
        let sent = drive(&mut c, 0, |c, command, _| answer_everything(c, command, 5));
        let last = sent.last().unwrap().1;
        assert_eq!(last, casic::cfg_cfg(casic::CFG_ALL, casic::CfgAction::Save));
        assert_eq!(
            c.steps().last().unwrap().outcome,
            Outcome::Acked { tries: 1 }
        );
        assert_eq!(c.steps().len(), 12);
    }

    #[test]
    fn deadlines_hold_across_the_clock_wrap() {
        let mut c = Configurator::new(Plan::BALLOON);
        let start = u32::MAX - 300;
        let mut first = None;
        let sent = drive(&mut c, start, |c, command, now| {
            // The first command goes unanswered once, across the wrap.
            if first.is_none() {
                first = Some(now);
                return;
            }
            answer_everything(c, command, 5);
        });
        assert_eq!(sent[0].0, start);
        assert_eq!(sent[1].0, start.wrapping_add(TIMEOUT));
        assert_eq!(sent[0].1, sent[1].1);
        assert_eq!(c.steps()[0].outcome, Outcome::Acked { tries: 2 });
    }

    #[test]
    fn a_dead_receiver_costs_a_bounded_time() {
        let mut c = Configurator::new(Plan::BALLOON);
        let sent = drive(&mut c, 0, |_, _, _| {});
        let tries = u32::from(Plan::BALLOON.max_tries);
        assert_eq!(sent.len() as u32, 11 * tries);
        assert_eq!(sent.last().unwrap().0, (11 * tries - 1) * TIMEOUT);
        assert_eq!(c.failures(), 11);
        assert!(
            c.steps()
                .iter()
                .all(|s| s.outcome == Outcome::NoReply { tries: 3 })
        );
        assert_eq!(c.model_check(), ModelCheck::NotRead);
    }

    #[test]
    fn zero_tries_means_one() {
        let plan = Plan {
            max_tries: 0,
            ..Plan::BALLOON
        };
        let mut c = Configurator::new(plan);
        let sent = drive(&mut c, 0, |_, _, _| {});
        assert_eq!(sent.len(), 11);
        assert!(
            c.steps()
                .iter()
                .all(|s| s.outcome == Outcome::NoReply { tries: 1 })
        );
    }

    #[test]
    fn steps_report_what_they_send() {
        let c = Configurator::new(Plan {
            save: true,
            ..Plan::BALLOON
        });
        let commands: Vec<Command> = c.steps().iter().map(|s| s.step.command()).collect();
        let mut want = the_balloons_commands();
        want.push(casic::cfg_cfg(casic::CFG_ALL, casic::CfgAction::Save));
        assert_eq!(commands, want);
        for s in c.steps() {
            let (msg, _) = message(&s.step.command());
            assert_eq!(msg, s.step.message());
        }
    }
}
