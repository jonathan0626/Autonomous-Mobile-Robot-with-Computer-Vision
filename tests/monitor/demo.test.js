"use strict";

const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const {initial, aim, read, interrupt, advance, sample} = require("../../demo/model.js");

const window = {};
vm.runInNewContext(fs.readFileSync(path.join(__dirname, "../../monitor/traces.js"), "utf8"), {window});
const {navigation, photo} = window.roverTraces;

test("lab starts aligned and comes to a stop near the beacon", () => {
  const s = initial();
  assert.equal(read(s).state, "Approaching");
  assert.equal((read(s).ratio * 100).toFixed(1), "29.5");
  for (let i = 0; i < 500; ++i) advance(s, 0.02);
  assert.equal(read(s).state, "Target reached");
  assert.ok(read(s).distance <= 116);
  assert.equal(read(s).speed, 0);
  assert.equal(read(s).turn, 0);
});

test("dragging the beacon behind the rover requires turning before driving", () => {
  const s = initial();
  aim(s, -20, -20);
  assert.deepEqual([s.bx, s.by], [70, 104]);
  assert.equal(read(s).state, "Searching");
  assert.equal(read(s).speed, 0);
  assert.ok(read(s).turn < 0);
  for (let i = 0; i < 100; ++i) advance(s, 0.02);
  assert.equal(read(s).state, "Approaching");
});

test("loss freezes the last command and stops motion at 300 ms", () => {
  const s = initial();
  const before = read(s);
  interrupt(s);
  aim(s, 100, 120);
  advance(s, 0.299);
  assert.equal(read(s).ratio, null);
  assert.equal(read(s).speed, before.speed);
  assert.equal(read(s).turn, before.turn);
  advance(s, 0.001);
  assert.equal(read(s).state, "Sensor fault");
  const pose = [s.x, s.y, s.angle];
  advance(s, 1);
  assert.deepEqual([s.x, s.y, s.angle], pose);
});

test("C++ replay never shows a fault or capture before its sample", () => {
  assert.equal(sample(navigation, 19199)[1], "BEACON_APPROACH");
  assert.deepEqual([...sample(navigation, 19200)].slice(1, 4), ["SENSOR_FAULT", 0, 0]);
  assert.equal(sample(photo, 6199)[1], "WAIT_SMILE");
  assert.equal(sample(photo, 6200)[6], "Capture triggered");
  assert.equal(sample(photo, 8199)[1], "COOLDOWN");
  assert.equal(sample(photo, 8200)[1], "WAIT_HAND");
});
