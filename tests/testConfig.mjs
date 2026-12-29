export const IS_FAST_TEST = process.env.TEST_FAST === '1';

export function heavyTestOptions(extra = {}) {
  return IS_FAST_TEST
    ? { skip: 'skipped in TEST_FAST=1 mode (run npm test or npm run test:all for full stress suite)', ...extra }
    : extra;
}
