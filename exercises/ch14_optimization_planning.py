"""Chapter 14 — Optimisation-based planning: STOMP's update.

CHOMP (appendix A1) follows the gradient of a cost. STOMP never differentiates anything. At every waypoint it has
K noisy copies of the path and the cost of each, and it moves the waypoint toward the cheap ones:

    P[k] = exp(-h * (cost[k] - min) / (max - min))    then normalised so that the K weights sum to 1
    update = sum over k of P[k] * noise[k]

``min`` and ``max`` are the cheapest and dearest of the K costs AT THAT WAYPOINT (each waypoint is weighed on its own).
The cheapest copy gets weight 1 before normalising, the dearest exp(-h). If all K costs are equal there is nothing to
prefer: give every copy the same weight.

Run the checks with:  python -m exercises check 14
"""


def stomp_update(costs, noise, h=10.0):
    """Return the probability-weighted noise at every waypoint, shape (T, J).

    costs: NumPy array (K, T), the cost of each of K rollouts at each of T waypoints.
    noise: NumPy array (K, T, J), what each rollout added to each waypoint (J joints).

    Hint: costs.min(axis=0) is one number per waypoint; np.einsum("kt,ktj->tj", p, noise) sums p[k] * noise[k].
    """
    raise NotImplementedError("TODO: implement stomp_update()")
