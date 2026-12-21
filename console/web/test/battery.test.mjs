import { test } from "node:test";
import assert from "node:assert/strict";
import { batteryChip } from "../js/battery.js";

const bat = (v, more = {}) => ({ v, raw: 1, measured: true, low_v: 11.3, ...more });

test("no battery field, no chip; no reading, a dash and no alarm", () => {
  assert.equal(batteryChip(undefined), null);
  const c = batteryChip(bat(null));
  assert.equal(c.low, false);
  assert.match(c.text, /—/);
});

test("below the line it is low, and it clears 0.2 V above", () => {
  assert.equal(batteryChip(bat(11.3)).low, false);
  const low = batteryChip(bat(11.29));
  assert.deepEqual([low.low, low.tone], [true, "crit"]);
  assert.match(low.text, /배터리 낮음 11\.3 V/);
  assert.equal(batteryChip(bat(11.45), true).low, true);
  assert.equal(batteryChip(bat(11.5), true).low, false);
  assert.equal(batteryChip(bat(11.45), false).low, false);
});

test("without a line from the vehicle nothing is low, and an unmeasured scale says so", () => {
  const c = batteryChip(bat(9, { low_v: undefined, measured: false }));
  assert.equal(c.low, false);
  assert.match(c.text, /약 9\.0 V/);
  assert.match(c.title, /멀티미터/);
});
