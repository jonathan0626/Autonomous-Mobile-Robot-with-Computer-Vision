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

test("the forecast and animation travel the full 300 ms before a sensor fault", () => {
  for (const frames of [[0.3], [0.1, 0.1, 0.1], Array(18).fill(1/60), Array(4).fill(0.08)]) {
    const s = initial();
    s.angle = 0;
    aim(s, 650, s.y);
    advance(s, 0.04);
    const start = s.x;
    interrupt(s);
    for (const dt of frames) advance(s, dt);
    assert.equal(read(s).state, "Sensor fault");
    assert.ok(Math.abs(s.x - start - 0.3 * 88) < 1e-9, "travel after loss: " + (s.x - start));
    assert.ok(Math.abs(s.seconds - 0.34) < 1e-9, "stop time: " + s.seconds);
    assert.equal(read(s).speed, 0);
    assert.equal(read(s).turn, 0);
  }
});

test("held steering follows the same arc across different frame rates", () => {
  const s = initial();
  aim(s, 585, 230);
  interrupt(s);
  assert.ok(s.last.speed > 0 && s.last.turn > 0);
  const forecast = structuredClone(s);
  for (let i = 0; i < 3; ++i) advance(forecast, 0.1);
  for (let i = 0; i < 18; ++i) advance(s, 1/60);
  assert.ok(Math.abs(s.angle - (initial().angle + s.last.turn * 1.75 * 0.3)) < 1e-9);
  for (const key of ["x", "y", "angle"]) assert.ok(Math.abs(s[key] - forecast[key]) < 1e-9, key);
});

test("C++ replay never shows a fault or capture before its sample", () => {
  assert.equal(sample(navigation, 19199)[1], "BEACON_APPROACH");
  assert.deepEqual([...sample(navigation, 19200)].slice(1, 4), ["SENSOR_FAULT", 0, 0]);
  assert.equal(sample(photo, 6199)[1], "WAIT_SMILE");
  assert.equal(sample(photo, 6200)[6], "Capture triggered");
  assert.equal(sample(photo, 8199)[1], "COOLDOWN");
  assert.equal(sample(photo, 8200)[1], "WAIT_HAND");
});
