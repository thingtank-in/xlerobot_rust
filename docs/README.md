# Docs

One page owns each mechanism. When a fact belongs to a page listed here, every other page says one sentence and links.

| Page | Owns |
|---|---|
| [design/architecture.md](design/architecture.md) | The process layout: threads, caches, data flow, crate responsibilities, what replaces each ROS 2 feature and why ROS 2 is not used. |
| [design/release-plan.md](design/release-plan.md) | The stages, their sim and hardware gates, which crate is released at which gate, and the rules that keep the generic crates reusable. |
| [robot/xlerobot.md](robot/xlerobot.md) | The hardware facts: ports, motor ids, bus sharing, cameras, calibration, servo gain and heat limits. |

The full task plan (ping-pong catch, juggle and pass) lives in
[xlerobot_playground/docs/pingpong-plan.md](https://github.com/thingtank-in/xlerobot_playground/blob/main/docs/pingpong-plan.md).
The training recipe lives in [xlerobot_rl/docs/sim2real.md](https://github.com/thingtank-in/xlerobot_rl/blob/main/docs/sim2real.md).
