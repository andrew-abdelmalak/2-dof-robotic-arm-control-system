const assert = require("node:assert/strict");
const { readFileSync } = require("node:fs");
const { join } = require("node:path");
const { test } = require("node:test");
const vm = require("node:vm");

test("the step readout shows the time of the plotted sample, including after reset", () => {
  const html = readFileSync(join(__dirname, "../site/index.html"), "utf8");
  const between = (start, end) => html.slice(html.indexOf(start), html.indexOf(end, html.indexOf(start)));
  const fields = {};
  const { reset, advance, drawReadout } = vm.runInNewContext(
    between("var P = { l1:", "/* workspace drawing */") +
    between("var rt = document", "function redraw()") +
    "({ reset, advance, drawReadout })",
    { reduce: true, document: { getElementById: id => fields[id] ??= {} } }
  );
  for (let run = 0; run < 2; run++) {
    reset();
    advance(0.1);
    drawReadout();
    assert.equal(fields["r-t"].textContent, "0.10");
    // simulate_position_regulation(t_end=0.1) gives 0.08846649 rad on both joints.
    assert.equal(fields["r-q"].textContent, "[0.088, 0.088]");
    assert.equal(fields["r-settle"].textContent, "2% band: not yet");
    advance(0.012);
    drawReadout();
    assert.equal(fields["r-t"].textContent, "0.10");
    assert.equal(fields["r-q"].textContent, "[0.088, 0.088]");
  }
});
