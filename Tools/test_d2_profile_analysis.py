#!/usr/bin/env python3
"""Focused tests for the average-tie ranking and Spearman correlation in Tools/d2_profile_analysis.py.
Usage: python3 Tools/test_d2_profile_analysis.py      (exit 0 = all pass). Dependencies: Python 3, numpy.
Expected values are hand-derived or computed by an independent brute-force rank definition
(rank_i = #{x_j < x_i} + (#{x_j == x_i} + 1) / 2), not by the implementation under test.
"""
import importlib.util, os, unittest
import numpy as np

_spec = importlib.util.spec_from_file_location(
    "d2_profile_analysis", os.path.join(os.path.dirname(os.path.abspath(__file__)), "d2_profile_analysis.py"))
d2 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(d2)


def brute_ranks(x):
    x = [float(v) for v in x]
    return np.array([sum(v < xi for v in x) + (sum(v == xi for v in x) + 1) / 2.0 for xi in x])


def brute_spearman(x, y):
    return float(np.corrcoef(brute_ranks(x), brute_ranks(y))[0, 1])


class AverageRankTests(unittest.TestCase):
    def test_no_ties_is_permutation_rank(self):
        np.testing.assert_array_equal(d2.rk([30, 10, 20, 40]), [3, 1, 2, 4])

    def test_repeated_values_share_mean_rank(self):
        # sorted: 1, 2, 2, 2, 5, 7, 7 -> ranks 1, 3, 3, 3, 5, 6.5, 6.5
        np.testing.assert_array_equal(d2.rk([7, 2, 5, 2, 1, 7, 2]), [6.5, 3, 5, 3, 1, 6.5, 3])

    def test_all_equal(self):
        np.testing.assert_array_equal(d2.rk([4, 4, 4, 4]), [2.5, 2.5, 2.5, 2.5])

    def test_binary_input(self):
        # three 0s -> rank 2, two 1s -> rank 4.5
        np.testing.assert_array_equal(d2.rk([1, 0, 0, 1, 0]), [4.5, 2, 2, 4.5, 2])

    def test_three_valued_input(self):
        # -1 x2 -> 1.5 ; 0 x3 -> 4 ; 1 x2 -> 6.5
        np.testing.assert_array_equal(d2.rk([0, -1, 1, 0, -1, 1, 0]), [4, 1.5, 6.5, 4, 1.5, 6.5, 4])

    def test_rank_sum_invariant(self):
        rng = np.random.default_rng(1)
        x = rng.integers(0, 5, 500)
        r = d2.rk(x)
        self.assertAlmostEqual(r.sum(), 500 * 501 / 2)
        np.testing.assert_allclose(r, brute_ranks(x))

    def test_order_independent_of_input_order(self):
        rng = np.random.default_rng(2)
        x = rng.integers(0, 3, 200).astype(float)
        p = rng.permutation(200)
        np.testing.assert_array_equal(d2.rk(x)[p], d2.rk(x[p]))


class SpearmanTests(unittest.TestCase):
    def test_no_ties_textbook_value(self):
        # d = (0, -1, 1, 0, 0); rho = 1 - 6*2/(5*24) = 0.9
        self.assertAlmostEqual(d2.sp([1, 2, 3, 4, 5], [1, 3, 2, 4, 5]), 0.9, places=12)

    def test_tied_data_hand_derived(self):
        # x = [0,0,1,1] -> ranks [1.5,1.5,3.5,3.5]; y = [1,2,3,4] -> ranks [1,2,3,4]
        # centred: x' = [-1,-1,1,1], y' = [-1.5,-0.5,0.5,1.5]; sum x'y' = 4, sum x'^2 = 4, sum y'^2 = 5 -> 4/sqrt(20)
        self.assertAlmostEqual(d2.sp([0, 0, 1, 1], [1, 2, 3, 4]), 4 / np.sqrt(20), places=12)

    def test_binary_vs_continuous_matches_brute_force(self):
        rng = np.random.default_rng(3)
        x = rng.integers(0, 2, 400); y = rng.normal(size=400) + 0.5 * x
        self.assertAlmostEqual(d2.sp(x, y), brute_spearman(x, y), places=12)

    def test_three_valued_vs_continuous_matches_brute_force(self):
        rng = np.random.default_rng(4)
        x = rng.choice([-1.0, 0.0, 1.0], 400, p=[0.2, 0.6, 0.2]); y = rng.normal(size=400) - 0.3 * np.abs(x)
        self.assertAlmostEqual(d2.sp(x, y), brute_spearman(x, y), places=12)

    def test_ties_on_both_sides(self):
        x = [1, 1, 2, 2, 3, 3, 3]; y = [5, 6, 5, 6, 7, 7, 5]
        self.assertAlmostEqual(d2.sp(x, y), brute_spearman(x, y), places=12)

    def test_old_double_argsort_differs_on_ties(self):
        # Regression guard: arbitrary unique ranks for a binary variable give a different (wrong) value.
        x = np.array([1, 0, 1, 0, 0, 1, 0, 1]); y = np.arange(8.0)
        old = float(np.corrcoef(np.argsort(np.argsort(x)), y)[0, 1])
        self.assertNotAlmostEqual(old, d2.sp(x, y), places=6)
        self.assertAlmostEqual(d2.sp(x, y), brute_spearman(x, y), places=12)

    def test_constant_input_is_nan(self):
        self.assertTrue(np.isnan(d2.sp([2, 2, 2], [1, 2, 3])))

    def test_monotone_with_ties_is_one(self):
        self.assertAlmostEqual(d2.sp([1, 1, 2, 3, 3], [10, 10, 20, 30, 30]), 1.0, places=12)


if __name__ == "__main__":
    unittest.main(verbosity=2)
