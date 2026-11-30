//! Cycle-accurate-ish bus tracing, for debugging firmware and for asserting on
//! protocol shape.
//!
//! The trace records *edges*, not levels: an I2C bus is only interesting at
//! transitions. Each event carries the simulated cycle so a test can assert
//! relative timing (a hold time, a stretch, a retry gap) without depending on
//! absolute cycle numbers.

use std::fmt::Write as _;

use crate::board::Board;
use crate::bus::Levels;

/// One transition on one bus.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct Edge {
    /// Simulated cycle at which the edge was observed.
    pub cycle: u64,
    /// Bus index.
    pub bus: usize,
    /// Levels *after* the edge.
    pub levels: Levels,
    /// What changed.
    pub kind: EdgeKind,
}

/// Which line moved, and in which direction.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum EdgeKind {
    SclRise,
    SclFall,
    SdaRise,
    SdaFall,
    /// Both lines moved in the same simulated cycle. Unusual on a real bus and
    /// worth surfacing: it usually means a driver changed both at once.
    Both,
}

impl EdgeKind {
    pub fn is_start(self, bus: &crate::bus::I2cBus) -> bool {
        // A START is SDA falling while SCL is high.
        self == EdgeKind::SdaFall && bus.scl_high()
    }

    pub fn is_stop(self, bus: &crate::bus::I2cBus) -> bool {
        self == EdgeKind::SdaRise && bus.scl_high()
    }
}

/// Rolling trace of bus edges, one per bus, with a bounded length so a long run
/// cannot exhaust memory.
pub struct Trace {
    events: Vec<Edge>,
    /// Simulated cycle of the most recent sample.
    cycle: u64,
    last: Vec<Levels>,
    capacity: usize,
    /// Count of events dropped because the capacity was reached.
    pub dropped: u64,
}

impl Trace {
    pub fn new(bus_count: usize, capacity: usize) -> Self {
        Trace {
            events: Vec::new(),
            cycle: 0,
            last: vec![
                Levels {
                    scl_high: true,
                    sda_high: true,
                };
                bus_count
            ],
            capacity,
            dropped: 0,
        }
    }

    /// Set the simulated cycle for subsequent samples.
    pub fn set_cycle(&mut self, cycle: u64) {
        self.cycle = cycle;
    }

    /// Sample all buses from a pre-collected level vector.
    pub fn sample_ref(&mut self, levels: &[Levels]) {
        for (bus, &now) in levels.iter().enumerate().take(self.last.len()) {
            let prev = self.last[bus];
            if now != prev {
                let kind = match (prev.scl_high != now.scl_high, prev.sda_high != now.sda_high) {
                    (true, false) => {
                        if now.scl_high {
                            EdgeKind::SclRise
                        } else {
                            EdgeKind::SclFall
                        }
                    }
                    (false, true) => {
                        if now.sda_high {
                            EdgeKind::SdaRise
                        } else {
                            EdgeKind::SdaFall
                        }
                    }
                    _ => EdgeKind::Both,
                };
                self.push(Edge {
                    cycle: self.cycle,
                    bus,
                    levels: now,
                    kind,
                });
                self.last[bus] = now;
            }
        }
    }

    fn push(&mut self, e: Edge) {
        if self.events.len() >= self.capacity {
            // Keep the most recent window: drop the oldest.
            self.events.remove(0);
            self.dropped += 1;
        }
        self.events.push(e);
    }

    pub fn events(&self) -> &[Edge] {
        &self.events
    }

    pub fn on_bus(&self, bus: usize) -> impl Iterator<Item = &Edge> {
        self.events.iter().filter(move |e| e.bus == bus)
    }

    pub fn clear(&mut self) {
        self.events.clear();
    }

    /// Render a compact multi-line trace for a failing test.
    pub fn render(&self) -> String {
        let mut s = String::new();
        for e in &self.events {
            let _ = writeln!(
                s,
                "{:>9} bus{:<2} {:<8} scl={} sda={}",
                e.cycle,
                e.bus,
                format!("{:?}", e.kind),
                e.levels.scl_high as u8,
                e.levels.sda_high as u8
            );
        }
        s
    }

    /// Number of edges seen on `bus`.
    pub fn count(&self, bus: usize) -> usize {
        self.on_bus(bus).count()
    }
}

/// Run the board for `cycles`, sampling an externally owned trace each cycle.
///
/// Prefer [`Board::install_trace`] and [`Board::run`]: the board then samples
/// its own trace, which keeps the trace in lockstep with fault application.
pub fn traced_run(board: &mut Board, trace: &mut Trace, cycles: u64) {
    for _ in 0..cycles {
        board.tick();
        trace.set_cycle(board.cycles);
        let levels: Vec<Levels> = (0..board.buses.len()).map(|b| board.levels(b)).collect();
        trace.sample_ref(&levels);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::board::standard_board;
    use crate::bus::Levels;
    use crate::transport::I2cTransport;

    fn edges(board: &Board) -> Vec<Edge> {
        board.trace.as_ref().unwrap().events().to_vec()
    }

    #[test]
    fn idle_board_produces_no_edges() {
        let mut board = standard_board();
        board.install_trace(4096);
        board.run(32);
        assert!(
            edges(&board).is_empty(),
            "an idle bus must be electrically static"
        );
    }

    #[test]
    fn a_transaction_only_touches_its_own_bus() {
        let mut board = standard_board();
        board.install_trace(65536);
        {
            let mut t = I2cTransport::new(&board, 0, 0, 100_000);
            t.start(&mut board);
            t.stop(&mut board);
        }
        let ev = edges(&board);
        assert!(!ev.is_empty(), "bus 0 must show edges");
        for e in &ev {
            assert_eq!(e.bus, 0, "only bus 0 may move: {e:?}");
        }
        // First edge of a START is SDA falling with SCL high.
        let first = &ev[0];
        assert_eq!(first.kind, EdgeKind::SdaFall);
        assert!(first.levels.scl_high);
    }

    #[test]
    fn a_full_transaction_records_a_plausible_number_of_clock_edges() {
        let mut board = standard_board();
        board.install_trace(262144);
        {
            let mut t = I2cTransport::new(&board, 0, 0, 100_000);
            // One address byte + its ACK = 9 SCL pulses, plus START and STOP.
            t.write(&mut board, crate::device::Address::new(0x70), &[]);
        }
        let ev = edges(&board);
        let scl_rises = ev.iter().filter(|e| e.kind == EdgeKind::SclRise).count();
        assert!(
            scl_rises >= 9,
            "address phase needs at least 9 SCL rises, saw {scl_rises}"
        );
        let sda_falls = ev.iter().filter(|e| e.kind == EdgeKind::SdaFall).count();
        assert!(sda_falls > 0, "data bits must pull SDA down");
    }

    #[test]
    fn trace_records_monotonic_cycles() {
        let mut board = standard_board();
        board.install_trace(65536);
        {
            let mut t = I2cTransport::new(&board, 0, 0, 100_000);
            t.start(&mut board);
            t.stop(&mut board);
        }
        let ev = edges(&board);
        for w in ev.windows(2) {
            assert!(
                w[0].cycle <= w[1].cycle,
                "cycles must not go backwards: {:?} then {:?}",
                w[0],
                w[1]
            );
        }
    }

    #[test]
    fn trace_capacity_drops_oldest_not_newest() {
        let mut t = Trace::new(1, 4);
        for i in 0..10u64 {
            t.push(Edge {
                cycle: i,
                bus: 0,
                levels: Levels {
                    scl_high: true,
                    sda_high: true,
                },
                kind: EdgeKind::SclRise,
            });
        }
        assert_eq!(t.events().len(), 4);
        assert_eq!(t.dropped, 6);
        assert_eq!(
            t.events().last().unwrap().cycle,
            9,
            "newest event must be retained"
        );
    }

    #[test]
    fn render_is_non_empty_and_mentions_the_bus() {
        let mut board = standard_board();
        board.install_trace(4096);
        {
            let mut t = I2cTransport::new(&board, 0, 0, 100_000);
            t.start(&mut board);
            t.stop(&mut board);
        }
        let text = board.trace.as_ref().unwrap().render();
        assert!(text.contains("bus0"), "render must label the bus");
        assert!(text.contains("Scl"), "render must mention clock edges");
    }
}
