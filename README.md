# Black-Box Adaptive Kirchhoff Routing on DAGs

**Model-free traffic engineering on directed acyclic graphs using regularized Beckmann–Kirchhoff potentials, dimensionless 3-sigma regime detection, and unified dynamic circuit nonlinearity ($k \in [1.67, 2.0]$).**

---

## Overview

In real-world data centers, CDNs, and backbone networks, routers rarely know the exact analytical latency function $D_i(f_i)$ or the true link capacities $C_i$. Networks regularly experience **gray failures** (partial capacity drops without link-down events), cross-traffic bursts, and noisy RTT telemetry.

This repository implements a **model-free ("black-box") adaptive Kirchhoff solver** in Go. The controller is completely isolated from link capacities, queueing formulas, and path enumerations (`AllPaths`) — it observes only two live telemetry metrics per edge:

1. Current flow $f_i$ (e.g., via eBPF or interface counters)
2. Noisy round-trip latency $\widetilde{d}_i$ ($\text{RTT}_i$)

### Mathematical Formulation & Core Mechanisms

* **Regularized Objective Function ($D_{\text{reg}}$):** Instead of $G_i = f_i / M_i^{1/(k-1)}$ (which requires known capacities $C_i$ and creates positive feedback under uncertainty), the controller minimizes a risk-averse regularized objective $D_{\text{reg}}(f) = \sum_i \int_0^{f_i} x^{k-1} M_i(x)\,dx$, leading to a non-degenerate, pure Ohm's law conductance:
  $$G_i = \frac{1}{\big(M_i\big)^{1/(k - 1)}}$$
  Because $G_i > 0$ strictly everywhere, the graph Laplacian $A \cdot \mathrm{diag}(G) \cdot A^T$ is always non-degenerate, and backup links naturally carry a background probing current without artificial flow-floor hacks.
* **Non-Parametric Marginal Cost Estimation ($M_i$):** Tracks the baseline propagation floor $\text{MinRTT}_i$ and estimates queueing delay $q_i = \max(0, \hat{d}_i - \text{MinRTT}_i)$. Using the quadratic queueing derivative property ($d'_i \propto q_i^2$), marginal cost is computed dimensionally consistently in milliseconds:
  $$M_i = \hat{d}_i + \frac{q_i^2}{\text{MinRTT}_i}$$
* **Dimensionless 3-Sigma Regime Detection ($Z$-score):** Computes $z_i = (\tilde{d}_i - \hat{d}_i) / \hat{\sigma}_i$ to separate stationary jitter ($|z_i| \le 3$, where conductances are smoothed to prevent Jensen's inequality losses) from genuine link degradation ($z_i > 3$, triggering rapid conductance drop and step-size acceleration).
* **Unified Dynamic Circuit Nonlinearity ($k$):** Preserves a single physical Ohm's law across the entire circuit — staying near Wardrop equilibrium ($k \approx 2.0$) in steady state and shifting toward curvature-matched braking ($k_{\text{opt}} = 5/3 \approx 1.67$) under congestion.

---

## Benchmark Topology (14-Node Multi-Tier Backbone)

The stress test runs for **400 telemetry ticks** on a **14-node, 22-edge** 5-tier backbone DAG (`20` end-to-end paths, `Demand = 360 Gbps`, ~75% nominal load) with $\pm 20\%$ log-normal RTT noise and $1.8\times$ micro-burst spikes:

* **Phase 1 (`t = 100..249`):** Simultaneous gray failure on North trunk `N1 -> N4` (`160 -> 85 Gbps`) and central cross-link `N5 -> N8` (`110 -> 50 Gbps`).
* **Phase 2 (`t = 250..399`):** North links recover, while South trunk `N3 -> N7` degrades (`160 -> 80 Gbps`).

```mermaid
graph LR
    S(("S<br/>Demand: 360 Gbps"))
    T(("T<br/>Sink"))
    N1["N1"]
    N2["N2"]
    N3["N3"]
    N4["N4"]
    N5["N5"]
    N6["N6"]
    N7["N7"]
    N8["N8"]
    N9["N9"]
    N10["N10"]
    N11["N11"]
    N12["N12"]

    S -- "180G / 3ms" --> N1
    S -- "160G / 5ms" --> N2
    S -- "170G / 7ms" --> N3

    N1 -- "160G->85G (t=100)<br/>4ms" --> N4
    N1 -- "110G / 3ms" --> N5
    N2 -- "130G / 4ms" --> N5
    N2 -- "120G / 5ms" --> N6
    N3 -- "110G / 3ms" --> N6
    N3 -- "160G->80G (t=250)<br/>4ms" --> N7

    N4 -- "140G / 5ms" --> N8
    N4 -- "100G / 4ms" --> N9
    N5 -- "110G->50G (t=100)<br/>3ms" --> N8
    N5 -- "120G / 4ms" --> N9
    N6 -- "110G / 4ms" --> N9
    N6 -- "130G / 5ms" --> N10
    N7 -- "150G / 4ms" --> N10

    N8 -- "170G / 3ms" --> N11
    N9 -- "120G / 4ms" --> N11
    N9 -- "130G / 4ms" --> N12
    N10 -- "170G / 3ms" --> N12

    N11 -- "210G / 3ms" --> T
    N12 -- "210G / 3ms" --> T

    linkStyle 3,11 stroke:#d9534f,stroke-width:3px
    linkStyle 8 stroke:#f0ad4e,stroke-width:3px
```

---

## Experimental Results (7 Algorithms)

All 6 competitors were given the complete list of 20 end-to-end paths (`FindAllPaths`), whereas **Adaptive Kirchhoff** operated purely on the node-edge incidence matrix without path enumeration:

| Algorithm | Avg Delay | Crisis Delay (`t=100..399`) | Peak Link Util | Flapping / tick | Step Time |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Static ECMP (Baseline)** | `8229.75` | `8259.28` | `93.8%` | `0.00` *(blind)* | `163 ns` |
| **Greedy Shortest-Path (OSPF/RTT)** | `17124.66` | `18299.76` | `214.1%` | `545.33` | `592 ns` |
| **Inverse-RTT Weights (Nginx)** | `8045.38` | `8099.49` | `116.1%` | `40.61` | `304 ns` |
| **Peak EWMA (Envoy / Finagle)** | `8075.01` | `8119.79` | `107.6%` | `12.45` | `341 ns` |
| **Multiplicative Weights (Hedge)** | `8349.27` | `8408.15` | `199.3%` | `42.12` | `1.09 µs` |
| **Bottleneck-RTT (CONGA / HULA)** | `8438.60` | `8512.42` | `130.4%` | `85.91` | `401 ns` |
| **Adaptive Kirchhoff (Black-Box)** | **`7849.12`** | **`7920.36`** | `146.2%` | `29.57` | **`10.61 µs`** |

### Key Takeaways

1. **1st Place in Steady & Crisis Latency:** Outperforms all 6 baselines, including production `Envoy Peak EWMA` (`7849.12` vs. `8075.01`), `Nginx Inverse-RTT` (`8045.38`), `Google Hedge / MWU` (`8349.27`), and `CONGA/HULA` (`8438.60`).
2. **Topology-Aware Routing in ~10.6 µs Without Path Enumeration:** Path-based methods treat the 20 routes as independent buckets and miss shared congested transit links. The Kirchhoff solver accounts for the entire graph structure in **`10.61 µs`** per tick while strictly enforcing flow conservation ($A f = I_{\text{ext}}$).
3. **Flapping Suppression:** Suppresses route oscillations under $\pm 20\%$ telemetry noise **18.4x better** than Greedy RTT (`29.57` vs. `545.33`).

---

## Project Structure & Quick Start

* `env.go` — 14-node multi-tier backbone environment and noisy RTT telemetry generator.
* `kirchhoff.go` — Model-free Adaptive Kirchhoff solver (3-sigma detector, $M_i$ estimator, dynamic $k$).
* `baselines.go` — DFS path enumerator and 6 baseline balancers (ECMP, Greedy RTT, Inverse-RTT, Peak EWMA, Hedge MWU, CONGA/HULA).
* `main.go` — 400-tick cascading failure benchmark runner.

```bash
git clone git@github.com:szolotarev82/adaptive-kirchhoff-routing.git
cd adaptive-kirchhoff-routing
go mod tidy
go run .
```

## Related Repositories & Background

* Part 1 (Quadratic Kirchhoff Routing on Data Center Fabrics): [kirchhoff-routing-benchmark](https://github.com/szolotarev82/kirchhoff-clos-te)
* Part 2 (Generalized Energetic Routing $k \ge 1$ on DAGs): [kirchhoff-dag-routing](https://github.com/szolotarev82/kirchhoff-dag-routing)
* Theoretical foundation based on Gabriel Kron's *Tensor Analysis of Networks* (1939), Martin Beckmann's variational traffic equilibrium (1956), and John Glen Wardrop's network equilibrium principles (1952).

## License

MIT License — free for academic and commercial use.
