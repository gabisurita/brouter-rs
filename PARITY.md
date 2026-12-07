# Parity and Benchmarks

Parity measurements compare `brouter-rs` release builds against `brouter.de` baseline fixtures synced on the same OSM `.rd5` snapshot.

## Summary

| Metric | `brouter-rs` | Reference (`brouter.de`) |
| :--- | :--- | :--- |
| Exact Coordinate Match | 17 / 18 routes | 18 / 18 |
| Exact Cost Match (`0.00%`) | 18 / 18 routes | 18 / 18 |
| Exact Ascend Match (`0 m`) | 18 / 18 routes | 18 / 18 |
| Distance Match | 0.00% on 17 / 18, -0.09% on Alt 3 | 18 / 18 |
| Max Time Delta | -0.08% | 0.00% |
| Preloaded Graph Load + Profile Warm | 6,110 ms (6,626 cells, 5.3M nodes, 12.9M edges) | - |
| Total Search Latency (18 routes, preloaded) | 30,178 ms | - |
| Total Search Latency (18 routes, lazy) | 146,561 ms | - |

## Route Distribution

Measured with `cargo run --release --example compare_routes` and `cargo run --release --example compare_routes -- --lazy`.

| Route | Profile | Points (RS / BR) | Dist Delta | Cost Delta | Time Delta | Ascend (RS / BR) | Preloaded | Lazy |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Clapham -> Hackney | `fastbike` | 918 / 918 | 0.00% | 0.00% | 0.00% | 12 / 12 m | 177 ms | 409 ms |
| Clapham -> Hackney | `fastbike-lowtraffic` | 911 / 911 | 0.00% | 0.00% | 0.00% | 12 / 12 m | 126 ms | 275 ms |
| Clapham -> Hackney | `fastbike-verylowtraffic` | 913 / 913 | 0.00% | 0.00% | 0.00% | 14 / 14 m | 115 ms | 263 ms |
| London -> Brighton | `fastbike` | 3221 / 3221 | 0.00% | 0.00% | -0.07% | 675 / 675 m | 848 ms | 3,280 ms |
| London -> Brighton | `fastbike-lowtraffic` | 3283 / 3283 | 0.00% | 0.00% | -0.03% | 798 / 798 m | 1,008 ms | 4,009 ms |
| London -> Brighton | `fastbike-verylowtraffic` | 3728 / 3728 | 0.00% | 0.00% | -0.03% | 594 / 594 m | 2,262 ms | 7,854 ms |
| London -> Oxford | `fastbike` | 3323 / 3323 | 0.00% | 0.00% | -0.03% | 551 / 551 m | 1,459 ms | 2,473 ms |
| London -> Oxford | `fastbike-lowtraffic` | 2795 / 2795 | 0.00% | 0.00% | -0.02% | 482 / 482 m | 1,253 ms | 2,916 ms |
| London -> Oxford | `fastbike-verylowtraffic` | 3920 / 3920 | 0.00% | 0.00% | 0.00% | 419 / 419 m | 1,648 ms | 6,768 ms |
| London -> Cardiff | `fastbike` | 7759 / 7759 | 0.00% | 0.00% | -0.02% | 1111 / 1111 m | 2,400 ms | 15,014 ms |
| London -> Cardiff | `fastbike-lowtraffic` | 7432 / 7432 | 0.00% | 0.00% | -0.01% | 1219 / 1219 m | 3,020 ms | 21,501 ms |
| London -> Cardiff | `fastbike-verylowtraffic` | 8848 / 8848 | 0.00% | 0.00% | -0.06% | 1159 / 1159 m | 3,681 ms | 38,992 ms |
| Richmond -> Windsor -> Marlow -> Oxford | `fastbike` | 2752 / 2752 | 0.00% | 0.00% | -0.03% | 433 / 433 m | 84 ms | 503 ms |
| Richmond -> Windsor -> Marlow -> Oxford | `fastbike-lowtraffic` | 2702 / 2702 | 0.00% | 0.00% | -0.03% | 445 / 445 m | 119 ms | 485 ms |
| Richmond -> Windsor -> Marlow -> Oxford | `fastbike-verylowtraffic` | 2870 / 2870 | 0.00% | 0.00% | -0.08% | 461 / 461 m | 213 ms | 912 ms |
| London -> Brighton Alt 1 | `fastbike-lowtraffic` | 2975 / 2975 | 0.00% | 0.00% | 0.00% | 900 / 900 m | 2,516 ms | 8,962 ms |
| London -> Brighton Alt 2 | `fastbike-lowtraffic` | 3156 / 3156 | 0.00% | 0.00% | -0.05% | 802 / 802 m | 4,532 ms | 13,669 ms |
| London -> Brighton Alt 3 | `fastbike-lowtraffic` | 3307 / 3309 | -0.09% | 0.00% | -0.07% | 859 / 859 m | 4,717 ms | 18,276 ms |

## Known Differences

| Difference | Scope | Cause |
| :--- | :--- | :--- |
| Travel time (`-0.01%` to `-0.08%`) | Routes containing `1.0 s` road steps | `brouter-rs` guards `recalc_track` direct-segment overrides with `beeline=yes` and accumulates kinematics in `f64`. Official BRouter triggers the beeline speed override on regular road steps taking `1.0 s` and accumulates in `f32`, adding 4 to 29 s on affected routes. |
| Equal-cost tie-breaking (`-0.09%` distance) | London -> Brighton Alt 3 | Both routes have exact integer routing cost `165,429` and ascend `859 m`. Priority queue tie-breaking on equal-cost states picks a parallel local street over a 103 km route. |
