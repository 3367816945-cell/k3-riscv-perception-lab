# 平台基准对比

| 指标 | 基线 | 候选 |
| --- | ---: | ---: |
| 主机名 | `<redacted>` | `<redacted>` |
| 架构 | x86_64 | riscv64 |
| 编译 ISA | x86_64 | rv64_a_f_d_c |
| CPU | AMD Ryzen 9 8945HX with Radeon Graphics | AMD Ryzen 9 8945HX with Radeon Graphics |
| 硬件线程 | 8 | 8 |
| 内存 GiB | 27.408 | 27.408 |
| 顺序内存 GiB/s | 38.746 | N/A（功能验证模式） |
| 依赖随机访问 Mops/s | 633.714 | N/A（功能验证模式） |
| 点云代理 FPS | 4253.206 | N/A（功能验证模式） |

> 对比时必须保证编译器版本、优化参数、输入规模和系统负载一致。
