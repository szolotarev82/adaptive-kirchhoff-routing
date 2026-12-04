package main

import (
	"fmt"
	"math"
	"time"
)

func main() {
	algos := []string{
		"Static ECMP (Baseline)",
		"Greedy Shortest-Path (OSPF/RTT)",
		"Inverse-RTT Weights (Nginx)",
		"Peak EWMA (Envoy / Finagle)",
		"Multiplicative Weights (Hedge)",
		"Bottleneck-RTT (CONGA / HULA)",
		"Adaptive Kirchhoff (Black-Box)",
	}

	sampleEnv := NewBackboneEnvironment()
	allPaths := FindAllPaths(sampleEnv.NumNodes, sampleEnv.Edges, 0, sampleEnv.NumNodes-1)

	totalTicks := 400
	fmt.Printf("=== 14-NODE BACKBONE BLACK-BOX BENCHMARK (%d nodes, %d edges, %d paths, Demand=%.0f Gbps) ===\n",
		sampleEnv.NumNodes, len(sampleEnv.Edges), len(allPaths), sampleEnv.Demand)
	fmt.Printf("%-32s | %-12s | %-14s | %-11s | %-12s | %-10s\n",
		"Algorithm", "Avg Delay", "Crisis Delay", "Peak Util", "Flapping/t", "Step Time")
	fmt.Println("-----------------------------------------------------------------------------------------------------------")

	for _, name := range algos {
		env := NewBackboneEnvironment()
		m := len(env.Edges)
		f := stepStaticECMP(allPaths, env.Demand, m)
		weights := uniformWeights(len(allPaths))
		peakState := make([]float64, len(allPaths))
		ak := NewAdaptiveKirchhoff(env.NumNodes, env.Edges, env.Demand)

		var sumDelay, sumCrisisDelay, maxUtilPeak, flapping float64
		var totalCompute time.Duration

		for t := 0; t < totalTicks; t++ {
			// Phase 1 (t=100..249): Double gray failure on North trunk (N1->N4) and mid-crosslink (N5->N8)
			if t == 100 {
				env.Edges[3].CurrCap = 85.0  // N1 -> N4 drops 160 -> 85 Gbps
				env.Edges[11].CurrCap = 50.0 // N5 -> N8 drops 110 -> 50 Gbps
			}
			// Phase 2 (t=250..399): North links recover, but South trunk (N3->N7) degrades
			if t == 250 {
				env.Edges[3].CurrCap = 160.0
				env.Edges[11].CurrCap = 110.0
				env.Edges[8].CurrCap = 80.0 // N3 -> N7 drops 160 -> 80 Gbps
			}

			delay, maxUtil, noisyRTT := env.MeasureTelemetry(f)
			sumDelay += delay
			if t >= 100 && t < 399 {
				sumCrisisDelay += delay
			}
			if maxUtil > maxUtilPeak {
				maxUtilPeak = maxUtil
			}

			prevF := append([]float64(nil), f...)
			start := time.Now()
			switch name {
			case "Static ECMP (Baseline)":
				f = stepStaticECMP(allPaths, env.Demand, m)
			case "Greedy Shortest-Path (OSPF/RTT)":
				weights, f = stepGreedyRTT(allPaths, weights, noisyRTT, env.Demand, m)
			case "Inverse-RTT Weights (Nginx)":
				weights, f = stepInverseRTT(allPaths, weights, noisyRTT, env.Demand, m)
			case "Peak EWMA (Envoy / Finagle)":
				weights, peakState, f = stepPeakEWMA(allPaths, weights, peakState, noisyRTT, env.Demand, m, t)
			case "Multiplicative Weights (Hedge)":
				weights, f = stepHedgeMWU(allPaths, weights, noisyRTT, env.Demand, m)
			case "Bottleneck-RTT (CONGA / HULA)":
				weights, f = stepCongaBottleneck(allPaths, weights, noisyRTT, env.Demand, m)
			case "Adaptive Kirchhoff (Black-Box)":
				f = ak.Step(f, noisyRTT, t)
			}
			totalCompute += time.Since(start)

			for i := 0; i < m; i++ {
				flapping += math.Abs(f[i] - prevF[i])
			}
		}

		fmt.Printf("%-32s | %12.2f | %14.2f | %10.1f%% | %12.2f | %10v\n",
			name, sumDelay/float64(totalTicks), sumCrisisDelay/299.0,
			maxUtilPeak*100.0, flapping/float64(totalTicks), totalCompute/time.Duration(totalTicks))
	}
}
