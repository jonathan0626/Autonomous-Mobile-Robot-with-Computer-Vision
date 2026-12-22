"use strict";

const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");
const {initial, aim, read, interrupt, advance, sample, replay, wheelTargets} = require("../../demo/model.js");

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
  assert.ok(read(s).turn > 0);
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
  assert.ok(s.last.speed > 0 && s.last.turn < 0);
  const forecast = structuredClone(s);
  for (let i = 0; i < 3; ++i) advance(forecast, 0.1);
  for (let i = 0; i < 18; ++i) advance(s, 1/60);
  assert.ok(Math.abs(s.angle - (initial().angle - s.last.turn * 1.75 * 0.3)) < 1e-9);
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

test("a positive turn drives the right wheel faster and points the nose left", () => {
  for (const direction of [-1, 1]) {
    const s = initial();
    s.angle = 0;
    aim(s, 590, s.y - direction * 70);
    const {speed, turn} = read(s);
    const {left, right} = wheelTargets(speed, turn);
    assert.equal(Math.sign(turn), direction);
    assert.equal(Math.sign(right - left), direction);
    advance(s, 0.05);
    assert.equal(Math.sign(s.angle), -direction);
    assert.equal(Math.sign(s.y - 307), -direction);
  }
  assert.deepEqual(wheelTargets(1, -0.05), {left: 1, right: 0.95});
  assert.deepEqual(wheelTargets(-1, 0.5), {left: -1, right: -0.5});
  assert.deepEqual(wheelTargets(0, 0.35), {left: -0.35, right: 0.35});
});

test("motion follows the durations of earlier commands even between irregular samples", () => {
  const rows = [[0, "DRIVE", 1, 0], [150, "DRIVE", 1, 0], [600, "STOP", 0, 0]];
  const at = replay(rows, "navigation");
  const origin = at(0).pose;
  const distance = t => Math.hypot(at(t).pose.x - origin.x, at(t).pose.y - origin.y);
  assert.ok(Math.abs(distance(300) / distance(600) - 0.5) < 1e-10);
  assert.ok(Math.abs(distance(150) / distance(600) - 0.25) < 1e-10);
  assert.deepEqual(at(850), at(600));
  assert.equal(at(599).row[1], "DRIVE");
  assert.deepEqual(at(0).pose, origin);
});

test("the patrol turns left and the framing adjustment advances only during its command", () => {
  const at = replay(photo, "photo");
  const before = at(1200).pose;
  assert.equal(at(1200).row[3], 0.35);
  assert.ok(at(1350).pose.angle < before.angle);
  assert.ok(at(1500).pose.angle < at(1350).pose.angle);
  assert.equal(at(1500).pose.x, before.x);
  assert.equal(at(4000).pose.angle, at(1500).pose.angle);
  assert.equal(at(4000).pose.x, before.x);
  assert.ok(at(4150).pose.x > before.x);
  assert.ok(at(4300).pose.x > at(4150).pose.x);
  assert.equal(at(6200).pose.x, at(4300).pose.x);
  assert.deepEqual(at(1200).pose, before);
});

test("photography follows recorded events through cooldown, reset and re-timing", () => {
  const at = replay(photo.map(([ms,...fields]) => [ms * 2, ...fields]), "photo");
  assert.equal(at(4000).pose.hand, true);
  assert.equal(at(4600).pose.face, false);
  assert.equal(at(5800).pose.face, true);
  for (const [ms, count] of [[10999,0],[11000,1],[12399,7],[12400,8],[16399,8],[16400,0]]) {
    assert.equal(at(ms).pose.smiles, count);
  }
  assert.equal(at(16400).pose.face, false);
  assert.equal(at(16400).event[6], "Ready again");
});

test("navigation keeps the beacon through sensor loss and latches at the fault sample", () => {
  const at = replay(navigation, "navigation");
  assert.ok(!at(13699).pose.beacon);
  assert.ok(at(13700).pose.beacon);
  assert.equal(at(18999).pose.lostAt, null);
  assert.equal(at(19000).pose.lostAt, 18900);
  assert.ok(!at(19199).pose.fault);
  const {pose, event} = at(19200);
  assert.ok(pose.fault && pose.beacon);
  assert.equal(event[0] - pose.lastSignal, 300);
  assert.deepEqual(at(20500).pose, pose);
});
