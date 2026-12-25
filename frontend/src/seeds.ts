// Lists of seeds as a form's box has them: a scenario's (its Design view) and a benchmark's.

export const MOST_SEEDS = 1000; // in one list

/** Seeds as typed: "0-9", "0, 1, 2" or both ("0-4, 7"). Throws, saying why, where they aren't. */
export function readSeeds(text: string, what: string): number[] {
  const seeds: number[] = [];
  for (const part of text.replace(/\s*-\s*/g, "-").split(/[\s,]+/).filter(Boolean)) {
    const range = /^(\d+)(?:-(\d+))?$/.exec(part);
    if (!range) throw new Error(`${what} are whole numbers, like 0-9 or 0, 1, 2: "${part}" isn't.`);
    const [first, last] = [Number(range[1]), Number(range[2] ?? range[1])];
    if (last < first) throw new Error(`${what}: ${part} goes from high to low.`);
    if (seeds.length + last - first >= MOST_SEEDS) throw new Error(`${what}: that's more than ${MOST_SEEDS}.`);
    for (let seed = first; seed <= last; seed++) seeds.push(seed);
  }
  const twice = seeds.find((seed, i) => seeds.indexOf(seed) !== i);
  if (twice !== undefined) throw new Error(`${what}: ${twice} is there twice.`);
  return seeds;
}

/** Seeds as their box shows them: three or more in a row as a range ("0-9, 20"). */
export function seedRanges(seeds: readonly number[]): string {
  const parts: string[] = [];
  for (let i = 0; i < seeds.length; ) {
    let j = i;
    while (j + 1 < seeds.length && seeds[j + 1] === seeds[j] + 1) j++;
    if (j - i < 2) j = i;
    parts.push(j > i ? `${seeds[i]}-${seeds[j]}` : String(seeds[i]));
    i = j + 1;
  }
  return parts.join(", ");
}
