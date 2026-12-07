/**
 * Deterministic 32-bit PRNG (mulberry32) shared with Python (tools/export_fixtures.py).
 *
 * Uses uint32 modular arithmetic (`>>> 0` and `Math.imul`) so Python and TypeScript
 * reproduce identical sample sequences bit-for-bit across seeds.
 */

export type Rng = () => number;

/**
 * Create a deterministic PRNG returning uniform floats in [0, 1).
 */
export function mulberry32(seed: number): Rng {
  let state = seed >>> 0;
  return (): number => {
    state = (state + 0x6d2b79f5) >>> 0;
    let t = Math.imul(state ^ (state >>> 15), 1 | state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/**
 * Sample uniformly in [low, high) using the provided RNG.
 */
export function uniform(rng: Rng, low: number, high: number): number {
  return low + (high - low) * rng();
}
