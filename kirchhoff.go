package main

import (
	"math"

	"gonum.org/v1/gonum/mat"
)

// AdaptiveKirchhoff implements a model-free ("black-box") Kirchhoff router
// using dimensionless 3-sigma regime detection, queueing-delay curvature,
// and smoothed nodal conductances without explicit path enumeration.
type AdaptiveKirchhoff struct {
	NumNodes   int
	Edges      []Edge
	Demand     float64
	MinRTT     []float64 // Estimated base propagation delay T0 (minimum observed smoothed RTT)
	SmoothRTT  []float64 // Exponentially smoothed RTT per edge
	NoiseVar   []float64 // Rolling variance of stationary telemetry noise
	SmoothG    []float64 // Filtered edge conductances to prevent Jensen's inequality losses
	GlobalK    float64   // Unified circuit nonlinearity order k
	LockedZero []bool
}

func NewAdaptiveKirchhoff(numNodes int, edges []Edge, demand float64) *AdaptiveKirchhoff {
	m := len(edges)
	return &AdaptiveKirchhoff{
		NumNodes:   numNodes,
		Edges:      edges,
		Demand:     demand,
		MinRTT:     make([]float64, m),
		SmoothRTT:  make([]float64, m),
		NoiseVar:   make([]float64, m),
		SmoothG:    make([]float64, m),
		GlobalK:    2.0,
		LockedZero: make([]bool, m),
	}
}

func (ak *AdaptiveKirchhoff) Step(f []float64, noisyRTT []float64, tick int) []float64 {
	m := len(ak.Edges)

	maxZScore := 0.0
	maxQueueRatio := 0.0
	sumRelNoise := 0.0

	for i := 0; i < m; i++ {
		if tick == 0 {
			ak.SmoothRTT[i] = noisyRTT[i]
			ak.MinRTT[i] = noisyRTT[i]
			ak.NoiseVar[i] = math.Pow(0.1*noisyRTT[i], 2)
			continue
		}

		// 1. Dimensionless Z-score deviation check (3-sigma rule)
		err := noisyRTT[i] - ak.SmoothRTT[i]
		sigma := math.Sqrt(ak.NoiseVar[i])
		zScore := err / math.Max(sigma, 1e-6)
		if zScore > maxZScore {
			maxZScore = zScore
		}

		// Update noise variance only on stationary points (|z| <= 3)
		if math.Abs(zScore) <= 3.0 {
			ak.NoiseVar[i] = 0.85*ak.NoiseVar[i] + 0.15*(err*err)
		}
		ak.SmoothRTT[i] = 0.70*ak.SmoothRTT[i] + 0.30*noisyRTT[i]

		// Track baseline propagation floor (slowly relax upward to adapt to permanent shifts)
		if ak.SmoothRTT[i] < ak.MinRTT[i] {
			ak.MinRTT[i] = ak.SmoothRTT[i]
		} else {
			ak.MinRTT[i] = 0.995*ak.MinRTT[i] + 0.005*ak.SmoothRTT[i]
		}

		// 2. Dimensionless queueing intensity and relative noise
		queueDelay := math.Max(0.0, ak.SmoothRTT[i]-ak.MinRTT[i])
		qRatio := queueDelay / math.Max(ak.MinRTT[i], 1e-6)
		if qRatio > maxQueueRatio {
			maxQueueRatio = qRatio
		}
		sumRelNoise += math.Sqrt(ak.NoiseVar[i]) / math.Max(ak.SmoothRTT[i], 1e-6)

		if ak.LockedZero[i] && zScore < 0 {
			ak.LockedZero[i] = false
		}
	}

	// 3. Unified global nonlinearity order k centered around Wardrop equilibrium (k = 2.0):
	// Shifts toward 1.67 under congestion ("brake"), stays near 2.0 in steady state
	pClamped := math.Min(2.0, maxQueueRatio)
	ak.GlobalK = 2.0 - 0.33*(pClamped/2.0)

	// 4. Compute pure Ohm's law conductances G_i = 1 / marginalCost^(1/(k-1))
	power := 1.0 / (ak.GlobalK - 1.0)
	meanRelNoise := sumRelNoise / float64(m)
	gSmoothFactor := 1.0 / (1.0 + 6.0*meanRelNoise)

	for i := 0; i < m; i++ {
		if ak.LockedZero[i] {
			ak.SmoothG[i] = 1e-12
			continue
		}

		queueDelay := math.Max(0.0, ak.SmoothRTT[i]-ak.MinRTT[i])
		queueBarrier := (queueDelay * queueDelay) / math.Max(ak.MinRTT[i], 1e-6)
		marginalCost := math.Max(1e-6, ak.SmoothRTT[i]+queueBarrier)

		targetG := 1.0 / math.Pow(marginalCost, power)

		if tick == 0 {
			ak.SmoothG[i] = targetG
		} else if targetG < ak.SmoothG[i] && maxZScore > 3.0 {
			// Fast downward drop on 3-sigma congestion spike
			ak.SmoothG[i] = 0.40*ak.SmoothG[i] + 0.60*targetG
		} else {
			// Smooth filtering in stationary regime to eliminate Jensen's inequality loss
			ak.SmoothG[i] = (1.0-gSmoothFactor)*ak.SmoothG[i] + gSmoothFactor*targetG
		}
	}

	phi := solveKirchhoffPotentials(ak.NumNodes, ak.Edges, ak.SmoothG, ak.Demand)

	// 5. Adaptive step size alpha
	alpha := 0.25
	if tick == 0 {
		alpha = 0.20
	} else if maxZScore > 3.0 {
		regimeShift := 1.0 - 3.0/maxZScore
		alpha = math.Min(0.75, alpha+0.45*regimeShift)
	}

	for i := 0; i < m; i++ {
		if phi[i] < 0 {
			if f[i] <= 1e-4*ak.Demand {
				ak.LockedZero[i] = true
				phi[i] = 0
			} else {
				maxAlpha := f[i] / (f[i] - phi[i])
				if maxAlpha < alpha {
					alpha = maxAlpha
				}
			}
		}
	}

	nextF := make([]float64, m)
	for i := 0; i < m; i++ {
		nextF[i] = f[i] + alpha*(phi[i]-f[i])
		if nextF[i] < 0 {
			nextF[i] = 0
		}
	}
	return nextF
}

func solveKirchhoffPotentials(n int, edges []Edge, G []float64, demand float64) []float64 {
	dim := n - 1
	L := mat.NewDense(dim, dim, nil)
	rhs := mat.NewVecDense(dim, nil)
	rhs.SetVec(0, demand)

	for i, e := range edges {
		g := G[i]
		u, v := e.From, e.To
		if u < dim {
			L.Set(u, u, L.At(u, u)+g)
			if v < dim {
				L.Set(u, v, L.At(u, v)-g)
			}
		}
		if v < dim {
			L.Set(v, v, L.At(v, v)+g)
			if u < dim {
				L.Set(v, u, L.At(v, u)-g)
			}
		}
	}

	var U mat.VecDense
	if err := U.SolveVec(L, rhs); err != nil {
		for d := 0; d < dim; d++ {
			L.Set(d, d, L.At(d, d)+1e-9)
		}
		_ = U.SolveVec(L, rhs)
	}

	potentials := make([]float64, n)
	for d := 0; d < dim; d++ {
		potentials[d] = U.AtVec(d)
	}

	phi := make([]float64, len(edges))
	for i, e := range edges {
		phi[i] = G[i] * (potentials[e.From] - potentials[e.To])
	}
	return phi
}
