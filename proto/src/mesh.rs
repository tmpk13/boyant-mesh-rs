//! The LoRa mesh: embedded-nano-mesh carried over the STM32WL's radio,
//! behind a transport trait, with nano-mesh-telemetry packets.
//!
//! embedded-nano-mesh is written for a byte stream: a node writes three
//! start bytes and a 40-byte packet to a serial port and reads bytes back
//! one at a time. A LoRa radio moves whole frames instead, so [`Pipe`]
//! stands between them: what the node writes is cut into 43-byte frames
//! for the radio, and each frame the radio receives is fed back to the node
//! as bytes. The node keeps doing what makes it a mesh: it numbers its
//! packets, drops the duplicates it has seen, delivers the ones addressed
//! to it and forwards the rest while their lifetime lasts - which is how
//! the balloon repeats a ground node's frame.
//!
//! The balloon sleeps between wakes, so it is a member and a repeater only
//! inside its mesh slot: frames sent while it sleeps are not heard.
//!
//! [`Mesh`] is the seam: the firmware's radio task drives a `Mesh` and
//! knows nothing of embedded-nano-mesh, so telemetry-in-midair-rs's
//! leaf/repeater frames, or any other protocol, can replace [`NanoMesh`]
//! without touching it.

use embedded_nano_mesh::{
    ExactAddressType, LifeTimeType, Node, NodeConfig, PacketDataBytes,
};
use heapless08::{Deque, Vec};
use nano_mesh_telemetry::{
    Measurement, MeasurementKind, NodeStatsPacket, SensorId, SensorPacket, TelemetryPacket,
    MAX_MEASUREMENTS,
};

use crate::health::Readings;

/// The packet embedded-nano-mesh puts on the wire, and the frame the radio
/// carries: three start bytes and the 40-byte packet.
pub const PACKET_LEN: usize = embedded_nano_mesh_packet_len();
pub const FRAME_LEN: usize = 3 + PACKET_LEN;

const fn embedded_nano_mesh_packet_len() -> usize {
    // Source, destination, id, lifetime, flags (one byte each with the
    // default one-byte addresses), the data length (two bytes), 32 bytes of
    // data and a one-byte checksum.
    5 + 2 + 32 + 1
}

/// Frames waiting either way.
const QUEUE: usize = 4;

/// What a mesh protocol does for the radio task.
pub trait Mesh {
    /// Queue a payload this board originates, to every node within
    /// `lifetime` hops.
    fn originate(&mut self, payload: &[u8], lifetime: u8) -> Result<(), MeshError>;
    /// A frame the radio received.
    fn received(&mut self, frame: &[u8], now_ms: u32);
    /// The next frame to put on the air at `now_ms`, if one is due.
    fn next_frame(&mut self, now_ms: u32) -> Option<Vec<u8, FRAME_LEN>>;
    /// The next payload addressed to this board (or broadcast), with its
    /// source address.
    fn delivered(&mut self) -> Option<(u32, Vec<u8, 32>)>;
    /// Counts for the node's statistics.
    fn stats(&self) -> MeshStats;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum MeshError {
    /// The payload does not fit a packet.
    TooLong,
    /// The send queue is full.
    QueueFull,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MeshStats {
    pub tx_frames: u16,
    pub rx_frames: u16,
    pub rx_bad: u16,
    pub rx_useful: u16,
    pub tx_fail: u16,
    pub queue_full: u16,
}

/// The byte pipe between embedded-nano-mesh and a frame radio.
#[derive(Debug, Default)]
pub struct Pipe {
    tx: Vec<u8, FRAME_LEN>,
    out: Deque<Vec<u8, FRAME_LEN>, QUEUE>,
    rx: Deque<u8, { FRAME_LEN * QUEUE }>,
    dropped: u16,
}

impl embedded_io::ErrorType for Pipe {
    type Error = core::convert::Infallible;
}

impl embedded_io::Read for Pipe {
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        let mut n = 0;
        while n < buf.len() {
            match self.rx.pop_front() {
                Some(b) => {
                    buf[n] = b;
                    n += 1;
                }
                None => break,
            }
        }
        Ok(n)
    }
}

impl embedded_io::ReadReady for Pipe {
    fn read_ready(&mut self) -> Result<bool, Self::Error> {
        Ok(!self.rx.is_empty())
    }
}

impl embedded_io::Write for Pipe {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        for &b in buf {
            // A frame starts with three 'x': a lone start byte after a
            // partial frame begins a new one rather than extending junk.
            if self.tx.is_full() {
                self.tx.clear();
            }
            let _ = self.tx.push(b);
            if self.tx.is_full() {
                let frame = core::mem::take(&mut self.tx);
                if self.out.push_back(frame).is_err() {
                    self.dropped = self.dropped.saturating_add(1);
                }
            }
        }
        Ok(buf.len())
    }

    fn flush(&mut self) -> Result<(), Self::Error> {
        Ok(())
    }
}

impl Pipe {
    /// Feed a received frame to the node as bytes. A frame of the wrong
    /// length is not this protocol's and is dropped.
    pub fn deliver(&mut self, frame: &[u8]) -> bool {
        if frame.len() != FRAME_LEN || self.rx.capacity() - self.rx.len() < frame.len() {
            return false;
        }
        for &b in frame {
            let _ = self.rx.push_back(b);
        }
        true
    }

    pub fn take_frame(&mut self) -> Option<Vec<u8, FRAME_LEN>> {
        self.out.pop_front()
    }

    pub fn pending_bytes(&self) -> usize {
        self.rx.len()
    }
}

/// embedded-nano-mesh as a [`Mesh`].
pub struct NanoMesh {
    node: Node,
    pipe: Pipe,
    stats: MeshStats,
    delivered: Deque<(u32, Vec<u8, 32>), QUEUE>,
}

impl NanoMesh {
    /// A node at `address` (1 to 255) that waits `listen_ms` between its own
    /// transmissions, which must exceed a frame's time on air.
    pub fn new(address: u8, listen_ms: u32) -> Option<Self> {
        let device_address = ExactAddressType::new(address)?;
        Some(Self {
            node: Node::new(NodeConfig {
                device_address,
                listen_period: listen_ms,
            }),
            pipe: Pipe::default(),
            stats: MeshStats::default(),
            delivered: Deque::new(),
        })
    }

    /// Run the node until the pipe's received bytes are consumed, or at most
    /// one frame's worth of steps per queued frame plus one: the node reads
    /// one byte per step.
    fn pump(&mut self, now_ms: u32) {
        let bound = self.pipe.pending_bytes() + 2;
        for _ in 0..bound {
            if let Err(e) = self.node.update(&mut self.pipe, now_ms) {
                if e.is_receive_queue_full || e.is_transit_queue_full {
                    self.stats.queue_full = self.stats.queue_full.saturating_add(1);
                }
            }
            while let Some(p) = self.node.receive() {
                self.stats.rx_useful = self.stats.rx_useful.saturating_add(1);
                let mut data = Vec::new();
                let _ = data.extend_from_slice(&p.data);
                let src = u32::from(p.source_device_identifier);
                if self.delivered.push_back((src, data)).is_err() {
                    self.stats.queue_full = self.stats.queue_full.saturating_add(1);
                }
            }
            if self.pipe.pending_bytes() == 0 {
                break;
            }
        }
    }
}

impl Mesh for NanoMesh {
    fn originate(&mut self, payload: &[u8], lifetime: u8) -> Result<(), MeshError> {
        let data = PacketDataBytes::from_slice(payload).map_err(|_| MeshError::TooLong)?;
        self.node
            .broadcast(data, LifeTimeType::from(lifetime))
            .map_err(|_| {
                self.stats.tx_fail = self.stats.tx_fail.saturating_add(1);
                MeshError::QueueFull
            })
    }

    fn received(&mut self, frame: &[u8], now_ms: u32) {
        self.stats.rx_frames = self.stats.rx_frames.saturating_add(1);
        if !self.pipe.deliver(frame) {
            self.stats.rx_bad = self.stats.rx_bad.saturating_add(1);
            return;
        }
        self.pump(now_ms);
    }

    fn next_frame(&mut self, now_ms: u32) -> Option<Vec<u8, FRAME_LEN>> {
        if let Some(f) = self.pipe.take_frame() {
            self.stats.tx_frames = self.stats.tx_frames.saturating_add(1);
            return Some(f);
        }
        self.pump(now_ms);
        let f = self.pipe.take_frame()?;
        self.stats.tx_frames = self.stats.tx_frames.saturating_add(1);
        Some(f)
    }

    fn delivered(&mut self) -> Option<(u32, Vec<u8, 32>)> {
        self.delivered.pop_front()
    }

    fn stats(&self) -> MeshStats {
        self.stats
    }
}

/// The balloon's sensor readings as nano-mesh-telemetry packets: the
/// BME688's four and the battery in one, the SCD40's CO2 and temperature
/// and the BMV080's PM2.5 in another. nano-mesh-telemetry has no kind for
/// a position, so the track goes down on the CC1200 only.
pub fn sensor_packets(r: &Readings, epoch: u32) -> [Option<TelemetryPacket>; 2] {
    fn packet(epoch: u32, items: &[(MeasurementKind, Option<f32>)]) -> Option<TelemetryPacket> {
        let empty = Measurement {
            kind: MeasurementKind::Unknown,
            value: 0.0,
        };
        let mut measurements = [empty; MAX_MEASUREMENTS];
        let mut count = 0;
        for &(kind, value) in items {
            if let Some(value) = value {
                if count < MAX_MEASUREMENTS {
                    measurements[count] = Measurement { kind, value };
                    count += 1;
                }
            }
        }
        (count > 0).then_some(TelemetryPacket::Sensor(SensorPacket {
            epoch,
            sensor_id: SensorId::Unknown,
            count: count as u8,
            measurements,
        }))
    }
    let centi = |v: i16| f32::from(v) / 100.0;
    [
        packet(
            epoch,
            &[
                (MeasurementKind::Temperature, r.temp_cc.map(centi)),
                (MeasurementKind::Humidity, r.rh_cpct.map(|v| f32::from(v) / 100.0)),
                (MeasurementKind::Pressure, r.pressure_pa.map(|v| v as f32 / 100.0)),
                (MeasurementKind::GasResistance, r.gas_ohm.map(|v| v as f32)),
                (MeasurementKind::Voltage, r.battery_mv.map(|v| f32::from(v) / 1000.0)),
            ],
        ),
        packet(
            epoch,
            &[
                (MeasurementKind::Co2, r.co2_ppm.map(f32::from)),
                (MeasurementKind::Temperature, r.scd40_temp_cc.map(centi)),
                (MeasurementKind::Pm25Env, r.pm2_5_dug.map(|v| f32::from(v) / 10.0)),
            ],
        ),
    ]
}

/// The node's statistics as nano-mesh-telemetry carries them.
pub fn node_stats(s: &MeshStats, epoch: u32, boots: u8, air_util_tx: f32) -> TelemetryPacket {
    TelemetryPacket::NodeStats(NodeStatsPacket {
        epoch,
        reboot_count: boots,
        tx_fail: s.tx_fail,
        rx_drop: s.queue_full,
        rx_useful: s.rx_useful,
        rx_overlap: 0,
        queue_full: s.queue_full,
        rx_bad: s.rx_bad,
        tx_timeout: 0,
        special_tx_fail: 0,
        num_online_nodes: 0,
        num_total_nodes: 0,
        channel_util: 0.0,
        air_util_tx,
    })
}

/// A telemetry packet's bytes for [`Mesh::originate`].
pub fn encode(p: &TelemetryPacket) -> Option<PacketDataBytes> {
    p.to_packet_data()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec as StdVec;

    #[test]
    fn a_frame_is_43_bytes() {
        let mut a = NanoMesh::new(1, 0).expect("address");
        a.originate(b"hello", 3).expect("queued");
        let f = a.next_frame(1_000).expect("a frame");
        assert_eq!(f.len(), FRAME_LEN);
        assert_eq!(FRAME_LEN, 43);
        assert_eq!(&f[..3], b"xxx");
        assert!(a.next_frame(1_001).is_none());
    }

    #[test]
    fn address_zero_is_refused() {
        assert!(NanoMesh::new(0, 100).is_none());
    }

    /// A radio medium: who hears whom.
    fn run(nodes: &mut [NanoMesh], hears: &[(usize, usize)], steps: u32) {
        for t in 1..=steps {
            let now = t * 1_000;
            let mut on_air: StdVec<(usize, StdVec<u8>)> = StdVec::new();
            for (i, n) in nodes.iter_mut().enumerate() {
                while let Some(f) = n.next_frame(now) {
                    on_air.push((i, f.to_vec()));
                }
            }
            for (from, frame) in on_air {
                for &(a, b) in hears {
                    if a == from {
                        nodes[b].received(&frame, now);
                    }
                }
            }
        }
    }

    #[test]
    fn two_nodes_exchange_frames() {
        let mut nodes = [NanoMesh::new(1, 500).expect("a"), NanoMesh::new(9, 500).expect("b")];
        nodes[0].originate(b"from the ground", 2).expect("queued");
        nodes[1].originate(b"from the balloon", 2).expect("queued");
        run(&mut nodes, &[(0, 1), (1, 0)], 5);
        let (src, data) = nodes[1].delivered().expect("b got it");
        assert_eq!(src, 1);
        assert_eq!(&data[..15], b"from the ground");
        let (src, data) = nodes[0].delivered().expect("a got it");
        assert_eq!(src, 9);
        assert_eq!(&data[..16], b"from the balloon");
    }

    #[test]
    fn the_balloon_repeats_a_ground_nodes_frame_once() {
        // Ground node 1 and node 2 cannot hear each other; the balloon (9)
        // hears both.
        let mut nodes = [
            NanoMesh::new(1, 500).expect("ground"),
            NanoMesh::new(9, 500).expect("balloon"),
            NanoMesh::new(2, 500).expect("far node"),
        ];
        nodes[0].originate(b"pad report", 3).expect("queued");
        run(&mut nodes, &[(0, 1), (1, 0), (1, 2), (2, 1)], 10);
        let (src, data) = nodes[2].delivered().expect("relayed by the balloon");
        assert_eq!(src, 1);
        assert_eq!(&data[..10], b"pad report");
        assert!(nodes[2].delivered().is_none(), "delivered once, not once per path");
        // The balloon delivered it to itself too (a broadcast) and forwarded
        // it; the far node's echo back did not come round again.
        assert!(nodes[1].delivered().is_some());
        assert!(nodes[1].delivered().is_none());
    }

    #[test]
    fn a_wrong_length_frame_is_counted_and_dropped() {
        let mut a = NanoMesh::new(1, 0).expect("a");
        a.received(&[0u8; 20], 5);
        assert_eq!(a.stats().rx_bad, 1);
        assert!(a.delivered().is_none());
    }

    #[test]
    fn readings_become_at_most_two_sensor_packets() {
        let r = Readings {
            battery_mv: Some(3_550),
            temp_cc: Some(-4_200),
            pressure_pa: Some(1_197),
            rh_cpct: Some(1_250),
            gas_ohm: Some(120_000),
            co2_ppm: Some(415),
            ..Default::default()
        };
        let [a, b] = sensor_packets(&r, 1_790_000_000);
        let a = a.expect("bme688 packet");
        let bytes = encode(&a).expect("fits 32 bytes");
        match TelemetryPacket::from_packet_data(&bytes).expect("decodes") {
            TelemetryPacket::Sensor(s) => {
                assert_eq!(s.count, 5);
                assert_eq!(s.epoch, 1_790_000_000);
                assert_eq!(s.measurements[0].kind, MeasurementKind::Temperature);
                assert!((s.measurements[0].value + 42.0).abs() < 0.001);
                assert!((s.measurements[2].value - 11.97).abs() < 0.001);
            }
            other => panic!("{other:?}"),
        }
        match b.expect("scd40 packet") {
            TelemetryPacket::Sensor(s) => assert_eq!(s.count, 1),
            other => panic!("{other:?}"),
        }
        let none = sensor_packets(&Readings::default(), 0);
        assert!(none[0].is_none() && none[1].is_none());
    }

    #[test]
    fn node_stats_fit_a_packet() {
        let p = node_stats(&MeshStats { tx_frames: 3, ..Default::default() }, 5, 2, 0.01);
        assert!(encode(&p).is_some());
    }
}
