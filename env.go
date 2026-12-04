package main

import (
	"math/rand"
)

// Edge represents a physical network link (true capacity CurrCap is hidden from all solvers).
type Edge struct {
	From, To int
	BaseCap  float64 // Nominal link capacity (Gbps)
	CurrCap  float64 // Actual hidden capacity (subject to gray failures)
	T0       float64 // Base propagation delay (ms)
}

// NetworkEnvironment simulates a live "black-box" network with noisy telemetry.
type NetworkEnvironment struct {
	NumNodes int
	Edges    []Edge
	Demand   float64
	Beta     float64
	Rng      *rand.Rand
}

// NewBackboneEnvironment builds a 14-node, 22-edge multi-tier backbone DAG.
// Nodes: 0:S (Source), 1..12: Core Routers, 13:T (Sink)
func NewBackboneEnvironment() *NetworkEnvironment {
	edges := []Edge{
		// Tier 1: Ingress from S (0)
		{From: 0, To: 1, BaseCap: 180, CurrCap: 180, T0: 3.0}, // 0: S -> N1 (North ingress)
		{From: 0, To: 2, BaseCap: 160, CurrCap: 160, T0: 5.0}, // 1: S -> N2 (Central ingress)
		{From: 0, To: 3, BaseCap: 170, CurrCap: 170, T0: 7.0}, // 2: S -> N3 (South ingress)

		// Tier 2: Core Distribution
		{From: 1, To: 4, BaseCap: 160, CurrCap: 160, T0: 4.0}, // 3: N1 -> N4 (degrades at t=100!)
		{From: 1, To: 5, BaseCap: 110, CurrCap: 110, T0: 3.0}, // 4: N1 -> N5
		{From: 2, To: 5, BaseCap: 130, CurrCap: 130, T0: 4.0}, // 5: N2 -> N5
		{From: 2, To: 6, BaseCap: 120, CurrCap: 120, T0: 5.0}, // 6: N2 -> N6
		{From: 3, To: 6, BaseCap: 110, CurrCap: 110, T0: 3.0}, // 7: N3 -> N6
		{From: 3, To: 7, BaseCap: 160, CurrCap: 160, T0: 4.0}, // 8: N3 -> N7 (degrades at t=250!)

		// Tier 3: Mid-Core Cross-Connects & Transit
		{From: 4, To: 8, BaseCap: 140, CurrCap: 140, T0: 5.0},  // 9: N4 -> N8
		{From: 4, To: 9, BaseCap: 100, CurrCap: 100, T0: 4.0},  // 10: N4 -> N9
		{From: 5, To: 8, BaseCap: 110, CurrCap: 110, T0: 3.0},  // 11: N5 -> N8 (degrades at t=100!)
		{From: 5, To: 9, BaseCap: 120, CurrCap: 120, T0: 4.0},  // 12: N5 -> N9
		{From: 6, To: 9, BaseCap: 110, CurrCap: 110, T0: 4.0},  // 13: N6 -> N9
		{From: 6, To: 10, BaseCap: 130, CurrCap: 130, T0: 5.0}, // 14: N6 -> N10
		{From: 7, To: 10, BaseCap: 150, CurrCap: 150, T0: 4.0}, // 15: N7 -> N10

		// Tier 4: Pre-Aggregation
		{From: 8, To: 11, BaseCap: 170, CurrCap: 170, T0: 3.0},  // 16: N8 -> N11
		{From: 9, To: 11, BaseCap: 120, CurrCap: 120, T0: 4.0},  // 17: N9 -> N11
		{From: 9, To: 12, BaseCap: 130, CurrCap: 130, T0: 4.0},  // 18: N9 -> N12
		{From: 10, To: 12, BaseCap: 170, CurrCap: 170, T0: 3.0}, // 19: N10 -> N12

		// Tier 5: Egress to T (13)
		{From: 11, To: 13, BaseCap: 210, CurrCap: 210, T0: 3.0}, // 20: N11 -> T
		{From: 12, To: 13, BaseCap: 210, CurrCap: 210, T0: 3.0}, // 21: N12 -> T
	}
	return &NetworkEnvironment{
		NumNodes: 14,
		Edges:    edges,
		Demand:   360.0, // Loaded backbone (~75% nominal utilization)
		Beta:     20.0,
		Rng:      rand.New(rand.NewSource(42)),
	}
}

// MeasureTelemetry returns ground-truth network delay, peak utilization, and noisy per-edge RTTs.
func (env *NetworkEnvironment) MeasureTelemetry(f []float64) (trueTotalDelay float64, maxUtil float64, noisyRTT []float64) {
	noisyRTT = make([]float64, len(env.Edges))
	for i, e := range env.Edges {
		util := f[i] / e.CurrCap
		if util > maxUtil {
			maxUtil = util
		}
		var trueEdgeDelay float64
		if util >= 0.99 {
			excess := util - 0.99
			trueEdgeDelay = e.T0 + env.Beta/(0.01*e.CurrCap) + 250.0*excess*excess
		} else {
			trueEdgeDelay = e.T0 + env.Beta/(e.CurrCap-f[i])
		}
		trueTotalDelay += f[i] * trueEdgeDelay

		// Apply ±20% log-normal telemetry noise and occasional 1.8x micro-burst spikes
		noise := 1.0 + 0.15*env.Rng.NormFloat64()
		if noise < 0.7 {
			noise = 0.7
		}
		if env.Rng.Float64() < 0.04 {
			noise *= 1.8
		}
		noisyRTT[i] = trueEdgeDelay * noise
	}
	return trueTotalDelay, maxUtil, noisyRTT
}
