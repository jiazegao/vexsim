import { mkdirSync } from "node:fs";
import { tmpdir } from "node:os";
import { join, resolve } from "node:path";
import { defineConfig, devices } from "@playwright/test";

// The end-to-end tests drive the built app (vexsim/ui/static) served by a real
// `vexsim ui` for this repository. VEXSIM_PYTHON names a Python that has vexsim and
// its [ui] extra installed (default: `python`). The runs it records go to RUNS, and what
// its benchmarks, sweeps and calibrations find to RESULTS (both emptied before the tests),
// not the repository's .vexsim.
//
// A second `vexsim ui` serves a folder with nothing in it (NEW, emptied before the tests), for
// the tests of a first run: e2e/start.spec.ts.
//
// A third serves FBLib's folder (github.com/jiazegao/FBLib, another repository), where
// VEXSIM_FBLIB_DIR names a checkout of it, for e2e/fblib.spec.ts, which is skipped elsewhere.
// Its runs and results go to folders of their own too, not the checkout's .vexsim.
//
// The three servers listen on VEXSIM_E2E_PORT and the two ports after it (default 8653), and
// with another port their folders are named for it, so two checkouts can run these tests at once.
// Their user's folder (the Build page's Toolchain settings) is USER, emptied before the tests,
// not the real user's.
const BASE = Number(process.env.VEXSIM_E2E_PORT ?? 8653);
const SUFFIX = BASE === 8653 ? "" : `-${BASE}`;
export const PORT = BASE;
export const TOKEN = "e2e-token";
export const RUNS = join(tmpdir(), `vexsim-e2e-runs${SUFFIX}`);
export const RESULTS = join(tmpdir(), `vexsim-e2e-results${SUFFIX}`);
export const NEW_PORT = BASE + 1;
export const NEW = join(tmpdir(), `vexsim-e2e-new-folder${SUFFIX}`);
export const NEW_URL = `http://127.0.0.1:${NEW_PORT}`;
export const FBLIB = process.env.VEXSIM_FBLIB_DIR ? resolve(process.env.VEXSIM_FBLIB_DIR) : "";
export const FBLIB_PORT = BASE + 2;
export const FBLIB_URL = `http://127.0.0.1:${FBLIB_PORT}`;
export const FBLIB_RUNS = join(tmpdir(), `vexsim-e2e-fblib-runs${SUFFIX}`);
export const FBLIB_RESULTS = join(tmpdir(), `vexsim-e2e-fblib-results${SUFFIX}`);
export const USER = join(tmpdir(), `vexsim-e2e-user${SUFFIX}`);
const python = process.env.VEXSIM_PYTHON ?? "python";
mkdirSync(NEW, { recursive: true }); // there for its server to open (e2e/setup.ts empties it)

export default defineConfig({
  testDir: "e2e",
  globalSetup: "./e2e/setup.ts",
  workers: 1, // one server for every test: one live run at a time, and the jobs share its cores
  timeout: 60_000,
  expect: { timeout: 30_000 },
  forbidOnly: !!process.env.CI,
  retries: process.env.CI ? 1 : 0,
  // on CI, failures are annotations too: the job's page shows them without its log
  reporter: process.env.CI ? [["list"], ["github"], ["html", { open: "never" }]] : "list",
  use: {
    baseURL: `http://127.0.0.1:${PORT}`,
    trace: "retain-on-failure",
  },
  projects: [{ name: "chromium", use: { ...devices["Desktop Chrome"], viewport: { width: 1280, height: 860 } } }],
  webServer: [
    {
      command: `"${python}" -m vexsim ui .. --port ${PORT} --no-browser --token ${TOKEN}`,
      url: `http://127.0.0.1:${PORT}/api/info`, // answers 401 (ready) without the token
      reuseExistingServer: false,
      timeout: 60_000,
      stdout: "pipe",
      // VEXSIM_LIST_OWN: the repository's own test programs (tests/cpp/routine_test) are listed,
      // for the tests that pick them; a team opening vexsim's checkout doesn't see them
      env: { VEXSIM_RUNS_DIR: RUNS, VEXSIM_RESULTS_DIR: RESULTS, VEXSIM_USER_DIR: USER, VEXSIM_LIST_OWN: "1" },
    },
    {
      // its runs and results are its own (in the folder's .vexsim), as a team's are
      command: `"${python}" -m vexsim ui "${NEW}" --port ${NEW_PORT} --no-browser --token ${TOKEN}`,
      url: `${NEW_URL}/api/info`,
      reuseExistingServer: false,
      timeout: 60_000,
      stdout: "pipe",
      env: { VEXSIM_USER_DIR: USER },
    },
    ...(FBLIB
      ? [
          {
            command: `"${python}" -m vexsim ui "${FBLIB}" --port ${FBLIB_PORT} --no-browser --token ${TOKEN}`,
            url: `${FBLIB_URL}/api/info`,
            reuseExistingServer: false,
            timeout: 60_000,
            stdout: "pipe" as const,
            env: { VEXSIM_RUNS_DIR: FBLIB_RUNS, VEXSIM_RESULTS_DIR: FBLIB_RESULTS, VEXSIM_USER_DIR: USER },
          },
        ]
      : []),
  ],
});
