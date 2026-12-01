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
| Preloaded Graph Load + Profile Warm | 7,190 ms (6,626 cells, 5.3M nodes, 12.9M edges) | - |
| Total Search Latency (18 routes, preloaded) | 40,564 ms | - |
| Total Search Latency (18 routes, lazy) | 157,089 ms | - |

## Route Distribution

Measured with `cargo run --release --example compare_routes` and `cargo run --release --example compare_routes -- --lazy`.

| Route | Profile | Points (RS / BR) | Dist Delta | Cost Delta | Time Delta | Ascend (RS / BR) | Preloaded | Lazy |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Clapham -> Hackney | `fastbike` | 918 / 918 | 0.00% | 0.00% | 0.00% | 12 / 12 m | 210 ms | 415 ms |
| Clapham -> Hackney | `fastbike-lowtraffic` | 911 / 911 | 0.00% | 0.00% | 0.00% | 12 / 12 m | 160 ms | 328 ms |
| Clapham -> Hackney | `fastbike-verylowtraffic` | 913 / 913 | 0.00% | 0.00% | 0.00% | 14 / 14 m | 152 ms | 301 ms |
| London -> Brighton | `fastbike` | 3221 / 3221 | 0.00% | 0.00% | -0.07% | 675 / 675 m | 1,214 ms | 3,553 ms |
| London -> Brighton | `fastbike-lowtraffic` | 3283 / 3283 | 0.00% | 0.00% | -0.03% | 798 / 798 m | 1,442 ms | 5,511 ms |
| London -> Brighton | `fastbike-verylowtraffic` | 3728 / 3728 | 0.00% | 0.00% | -0.03% | 594 / 594 m | 2,169 ms | 9,788 ms |
| London -> Oxford | `fastbike` | 3323 / 3323 | 0.00% | 0.00% | -0.03% | 551 / 551 m | 1,074 ms | 3,145 ms |
| London -> Oxford | `fastbike-lowtraffic` | 2795 / 2795 | 0.00% | 0.00% | -0.02% | 482 / 482 m | 1,276 ms | 3,429 ms |
| London -> Oxford | `fastbike-verylowtraffic` | 3920 / 3920 | 0.00% | 0.00% | 0.00% | 419 / 419 m | 2,272 ms | 8,078 ms |
| London -> Cardiff | `fastbike` | 7759 / 7759 | 0.00% | 0.00% | -0.02% | 1111 / 1111 m | 3,313 ms | 16,350 ms |
| London -> Cardiff | `fastbike-lowtraffic` | 7432 / 7432 | 0.00% | 0.00% | -0.01% | 1219 / 1219 m | 4,906 ms | 22,476 ms |
| London -> Cardiff | `fastbike-verylowtraffic` | 8848 / 8848 | 0.00% | 0.00% | -0.06% | 1159 / 1159 m | 5,678 ms | 39,404 ms |
| Richmond -> Windsor -> Marlow -> Oxford | `fastbike` | 2752 / 2752 | 0.00% | 0.00% | -0.03% | 433 / 433 m | 128 ms | 378 ms |
| Richmond -> Windsor -> Marlow -> Oxford | `fastbike-lowtraffic` | 2702 / 2702 | 0.00% | 0.00% | -0.03% | 445 / 445 m | 182 ms | 394 ms |
| Richmond -> Windsor -> Marlow -> Oxford | `fastbike-verylowtraffic` | 2870 / 2870 | 0.00% | 0.00% | -0.08% | 461 / 461 m | 277 ms | 686 ms |
| London -> Brighton Alt 1 | `fastbike-lowtraffic` | 2975 / 2975 | 0.00% | 0.00% | 0.00% | 900 / 900 m | 3,513 ms | 10,126 ms |
| London -> Brighton Alt 2 | `fastbike-lowtraffic` | 3156 / 3156 | 0.00% | 0.00% | -0.05% | 802 / 802 m | 5,716 ms | 16,501 ms |
| London -> Brighton Alt 3 | `fastbike-lowtraffic` | 3307 / 3309 | -0.09% | 0.00% | -0.07% | 859 / 859 m | 7,083 ms | 20,069 ms |

## Known Differences

| Difference | Scope | Cause |
| :--- | :--- | :--- |
| Travel time (`-0.01%` to `-0.08%`) | Routes containing `1.0 s` road steps | `brouter-rs` guards `recalc_track` direct-segment overrides with `beeline=yes` and accumulates kinematics in `f64`. Official BRouter triggers the beeline speed override on regular road steps taking `1.0 s` and accumulates in `f32`, adding 4 to 29 s on affected routes. |
| Equal-cost tie-breaking (`-0.09%` distance) | London -> Brighton Alt 3 | Both routes have exact integer routing cost `165,429` and ascend `859 m`. Priority queue tie-breaking on equal-cost states picks a parallel local street over a 103 km route. |
