package main

import (
	"math"
)

// FindAllPaths enumerates all simple paths from src to dst in a DAG via DFS.
func FindAllPaths(numNodes int, edges []Edge, src, dst int) [][]int {
	adj := make([][]int, numNodes)
	for eIdx, e := range edges {
		adj[e.From] = append(adj[e.From], eIdx)
	}

	var result [][]int
	var currentPath []int

	var dfs func(u int)
	dfs = func(u int) {
		if u == dst {
			pCopy := append([]int(nil), currentPath...)
			result = append(result, pCopy)
			return
		}
		for _, eIdx := range adj[u] {
			currentPath = append(currentPath, eIdx)
			dfs(edges[eIdx].To)
			currentPath = currentPath[:len(currentPath)-1]
		}
	}

	dfs(src)
	return result
}

func pathsToEdgeFlows(allPaths [][]int, pathWeights []float64, demand float64, numEdges int) []float64 {
	f := make([]float64, numEdges)
	for pIdx, edges := range allPaths {
		flow := pathWeights[pIdx] * demand
		for _, eIdx := range edges {
			f[eIdx] += flow
		}
	}
	return f
}

func uniformWeights(numPaths int) []float64 {
	w := make([]float64, numPaths)
	val := 1.0 / float64(numPaths)
	for i := range w {
		w[i] = val
	}
	return w
}

// 1. Static ECMP: Equal split across all discovered paths.
func stepStaticECMP(allPaths [][]int, demand float64, numEdges int) []float64 {
	return pathsToEdgeFlows(allPaths, uniformWeights(len(allPaths)), demand, numEdges)
}

// 2. Greedy Shortest-Path (Reactive OSPF/Dijkstra on live RTT).
func stepGreedyRTT(allPaths [][]int, currWeights, noisyRTT []float64, demand float64, numEdges int) ([]float64, []float64) {
	bestPath := 0
	bestRTT := math.Inf(1)
	for pIdx, edges := range allPaths {
		sumRTT := 0.0
		for _, eIdx := range edges {
			sumRTT += noisyRTT[eIdx]
		}
		if sumRTT < bestRTT {
			bestRTT = sumRTT
			bestPath = pIdx
		}
	}
	step := 0.20
	n := len(allPaths)
	nextWeights := make([]float64, n)
	for i := 0; i < n; i++ {
		nextWeights[i] = currWeights[i] * (1.0 - step)
	}
	nextWeights[bestPath] += step
	return nextWeights, pathsToEdgeFlows(allPaths, nextWeights, demand, numEdges)
}

// 3. Inverse-RTT Weights (Classic Proxy / Nginx / HAProxy style: w ~ 1 / RTT^2).
func stepInverseRTT(allPaths [][]int, currWeights, noisyRTT []float64, demand float64, numEdges int) ([]float64, []float64) {
	n := len(allPaths)
	invScores := make([]float64, n)
	sumScores := 0.0
	for pIdx, edges := range allPaths {
		sumRTT := 0.0
		for _, eIdx := range edges {
			sumRTT += noisyRTT[eIdx]
		}
		score := 1.0 / (sumRTT * sumRTT)
		invScores[pIdx] = score
		sumScores += score
	}
	nextWeights := make([]float64, n)
	for i := 0; i < n; i++ {
		target := invScores[i] / sumScores
		nextWeights[i] = 0.75*currWeights[i] + 0.25*target
	}
	return nextWeights, pathsToEdgeFlows(allPaths, nextWeights, demand, numEdges)
}

// 4. Peak EWMA (Envoy / Linkerd / Finagle production algorithm).
func stepPeakEWMA(allPaths [][]int, currWeights, peakState, noisyRTT []float64, demand float64, numEdges int, tick int) ([]float64, []float64, []float64) {
	decay := 0.85
	n := len(allPaths)
	invScores := make([]float64, n)
	sumScores := 0.0

	for pIdx, edges := range allPaths {
		sumRTT := 0.0
		for _, eIdx := range edges {
			sumRTT += noisyRTT[eIdx]
		}
		if tick == 0 || sumRTT > peakState[pIdx] {
			peakState[pIdx] = sumRTT
		} else {
			peakState[pIdx] = decay*peakState[pIdx] + (1.0-decay)*sumRTT
		}
		score := 1.0 / peakState[pIdx]
		invScores[pIdx] = score
		sumScores += score
	}

	nextWeights := make([]float64, n)
	for i := 0; i < n; i++ {
		target := invScores[i] / sumScores
		nextWeights[i] = 0.70*currWeights[i] + 0.30*target
	}
	return nextWeights, peakState, pathsToEdgeFlows(allPaths, nextWeights, demand, numEdges)
}

// 5. Multiplicative Weights Update / Hedge / EXP3 (Online Bandit Optimization / Google B4 style).
func stepHedgeMWU(allPaths [][]int, currWeights, noisyRTT []float64, demand float64, numEdges int) ([]float64, []float64) {
	eta := 0.35
	n := len(allPaths)
	pathRTT := make([]float64, n)
	minRTT := math.Inf(1)
	for pIdx, edges := range allPaths {
		sum := 0.0
		for _, eIdx := range edges {
			sum += noisyRTT[eIdx]
		}
		pathRTT[pIdx] = sum
		if sum < minRTT {
			minRTT = sum
		}
	}

	floor := 0.02 / float64(n)
	rawWeights := make([]float64, n)
	sumW := 0.0
	for i := 0; i < n; i++ {
		loss := (pathRTT[i] - minRTT) / math.Max(minRTT, 1.0)
		w := currWeights[i] * math.Exp(-eta*loss)
		if w < floor {
			w = floor
		}
		rawWeights[i] = w
		sumW += w
	}

	nextWeights := make([]float64, n)
	for i := 0; i < n; i++ {
		nextWeights[i] = rawWeights[i] / sumW
	}
	return nextWeights, pathsToEdgeFlows(allPaths, nextWeights, demand, numEdges)
}

// 6. CONGA / HULA Bottleneck-RTT (Data Center Flowlet Balancing).
func stepCongaBottleneck(allPaths [][]int, currWeights, noisyRTT []float64, demand float64, numEdges int) ([]float64, []float64) {
	n := len(allPaths)
	invScores := make([]float64, n)
	sumScores := 0.0
	for pIdx, edges := range allPaths {
		maxLinkRTT := 0.0
		for _, eIdx := range edges {
			if noisyRTT[eIdx] > maxLinkRTT {
				maxLinkRTT = noisyRTT[eIdx]
			}
		}
		score := 1.0 / (maxLinkRTT * maxLinkRTT)
		invScores[pIdx] = score
		sumScores += score
	}
	nextWeights := make([]float64, n)
	for i := 0; i < n; i++ {
		target := invScores[i] / sumScores
		nextWeights[i] = 0.75*currWeights[i] + 0.25*target
	}
	return nextWeights, pathsToEdgeFlows(allPaths, nextWeights, demand, numEdges)
}
