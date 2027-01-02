import numpy as np
import pytest

from utils.backend import Graph


def test_damping_exhaustion_retains_last_accepted_state():
    graph = Graph()
    pose = graph.var(1, 1e-6)
    graph.add(pose, lambda x: 1 + abs(x[0]), 1., 'contact')
    x, cost = graph.solve(np.array([0.]))
    assert x[0] == 0.
    assert cost == 1.


def test_covariance_uses_final_linearization_at_iteration_limit():
    graph = Graph()
    pose = graph.var(1, 1e-6)
    graph.add(pose, lambda x: x[0]**2 - 4., 1., 'nonlinear')
    x, _ = graph.solve(np.array([1.]), iters=1)
    assert x[0] > 2.
    assert graph.covariance()[0, 0] == pytest.approx(1 / (2*x[0])**2, rel=1e-5)
