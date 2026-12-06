//! The links under `bank::Node` (`DESIGN.md`, "Links"): what carries the
//! private frames between packs. The node is transport-free: it takes the
//! frames it receives (`Node::on_frame`) and gives the frames to send
//! (`Outputs::frames`), and runs on the link's [`Timing`](super::Timing)
//! and [`LinkState`](super::node::LinkState).

pub mod rs485;
