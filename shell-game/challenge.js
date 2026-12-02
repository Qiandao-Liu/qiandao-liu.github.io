"use strict";

const el = id => document.getElementById(id);
const speedInput = el("speed");
const startButton = el("start");
const choices = el("pick");
const presetButtons = [...document.querySelectorAll("[data-speed]")];
const choiceButtons = [...choices.querySelectorAll("button")];
const classSpeeds = [1, 4, 8, 12];
const labels = ["Left", "Middle", "Right"];
const records = [];
let active = null;

function setPhase(phase, label, message) {
  el("phase").dataset.phase = phase;
  el("phase").textContent = label;
  el("message").textContent = message;
}

function syncPresets() {
  for (const button of presetButtons) {
    button.setAttribute("aria-pressed", String(Number(button.dataset.speed) === speedInput.valueAsNumber));
  }
}

function setControls(locked) {
  startButton.disabled = speedInput.disabled = el("climb").disabled = locked;
  for (const button of presetButtons) button.disabled = locked;
}

function waitForPick() {
  return active !== null && active.guess !== undefined;
}

function startRound() {
  if (active || !speedInput.reportValidity()) return;
  const speed = speedInput.valueAsNumber;
  const seed = crypto.getRandomValues(new Uint32Array(1))[0];
  const round = makeRound(seed);
  const opening = draw(round, 0, true);
  const current = {
    speed, seed, round, player: new VisualPlayer(opening),
    last: -1, shown: 0, expected: Math.ceil(round.duration * fps / speed) + 1
  };
  active = current;
  setControls(true);
  el("predictions").hidden = true;
  el("frame-report").textContent = "";
  el("round").textContent = `Round ${records.length + 1} · ${speed}×`;
  setPhase("reveal", "Watch the ball", "Which cup is hiding the ball?");

  const start = performance.now() + 1000;
  function frame(now) {
    if (active !== current) return;
    if (now < start) {
      requestAnimationFrame(frame);
      return;
    }
    if (current.last === -1) {
      setPhase("shuffle", "Shuffling", "Follow the ball’s cup.");
    }
    const sample = Math.min(current.expected - 1, Math.floor((now - start) * fps / 1000));
    if (current.last !== sample) {
      const time = sample * speed / fps;
      current.player.see(draw(round, Math.min(round.duration, time)), time);
      current.shown++;
      current.last = sample;
    }
    if (sample < current.expected - 1) {
      requestAnimationFrame(frame);
      return;
    }
    current.guess = current.player.guess();
    setPhase("pick", "Your turn", "Where is the ball?");
    startButton.hidden = true;
    choices.hidden = false;
    choiceButtons[0].focus({preventScroll: true});
  }
  requestAnimationFrame(frame);
}

function updateScores() {
  const groups = new Map();
  let humanScore = 0;
  let robotScore = 0;
  for (const row of records) {
    if (!groups.has(row.speed)) groups.set(row.speed, {total: 0, human: 0, robot: 0, skipped: 0});
    const group = groups.get(row.speed);
    group.total++;
    group.human += Number(row.human === row.answer);
    group.robot += Number(row.vision === row.answer);
    group.skipped += Number(row.shown < row.expected);
    humanScore += Number(row.human === row.answer);
    robotScore += Number(row.vision === row.answer);
  }
  el("human-score").textContent = humanScore;
  el("robot-score").textContent = robotScore;
  el("trials").textContent = records.length === 1 ? "1 round played" : `${records.length} rounds played`;
  const rows = [...groups].sort(([a], [b]) => a - b).map(([speed, group]) => {
    const tr = document.createElement("tr");
    const cells = [`${speed}×`, `${group.human} / ${group.total}`, `${group.robot} / ${group.total}`, group.skipped];
    for (const value of cells) {
      const cell = document.createElement("td");
      cell.textContent = value;
      tr.append(cell);
    }
    return tr;
  });
  el("history-rows").replaceChildren(...rows);
  el("history").hidden = false;
}

function finishRound(human) {
  if (!waitForPick()) return;
  const {round, speed, seed, shown, expected, guess: vision} = active;
  const {answer, duration} = round;
  active = null;
  records.push({seed, speed, fps, shown, expected, human, vision, answer});
  updateScores();
  draw(round, duration, true);
  for (const [id, guess] of [["human-guess", human], ["robot-guess", vision], ["answer", answer]]) {
    const destination = el(id);
    destination.textContent = labels[guess];
    destination.dataset.correct = String(guess === answer);
  }
  el("predictions").hidden = false;
  const humanCorrect = human === answer;
  const robotCorrect = vision === answer;
  let outcome = "Both players missed.";
  if (humanCorrect && robotCorrect) outcome = "You both got it!";
  else if (humanCorrect) outcome = "You got it!";
  else if (robotCorrect) outcome = "The robot got this one.";
  setPhase("result", "Ball revealed", outcome + ` Ball: ${labels[answer].toLowerCase()}.`);
  el("frame-report").textContent = shown < expected
    ? `Both players saw ${shown} of ${expected} shuffle frames.`
    : `Both players saw all ${shown} shuffle frames.`;
  choices.hidden = true;
  setControls(false);
  startButton.hidden = false;
  if (el("climb").checked) {
    const next = classSpeeds.find(value => value > speed);
    speedInput.value = next ?? (speed === 12 ? 16 : Math.min(256, +(speed * 1.35).toFixed(2)));
    syncPresets();
  }
  startButton.textContent = `Play ${speedInput.valueAsNumber}× round`;
  startButton.focus({preventScroll: true});
}

for (const button of presetButtons) {
  button.addEventListener("click", () => {
    speedInput.value = button.dataset.speed;
    syncPresets();
    startButton.textContent = `Play ${button.dataset.speed}× round`;
  });
}
speedInput.addEventListener("input", () => {
  syncPresets();
  startButton.textContent = speedInput.validity.valid ? `Play ${speedInput.valueAsNumber}× round` : "Start round";
});
startButton.addEventListener("click", startRound);
for (const button of choiceButtons) {
  button.addEventListener("click", () => finishRound(Number(button.dataset.choice)));
}
document.addEventListener("keydown", event => {
  if (!waitForPick() || event.altKey || event.ctrlKey || event.metaKey || event.repeat) return;
  if (["1", "2", "3"].includes(event.key)) {
    event.preventDefault();
    finishRound(Number(event.key) - 1);
  }
});
document.addEventListener("visibilitychange", () => {
  if (!document.hidden || !active) return;
  active = null;
  choices.hidden = true;
  setControls(false);
  startButton.hidden = false;
  draw(makeRound(1), 0);
  setPhase("ready", "Ready", "The tab was hidden. Start a fresh round.");
});
el("save").addEventListener("click", () => {
  const url = URL.createObjectURL(new Blob([JSON.stringify(records, null, 2)], {type: "application/json"}));
  const link = document.createElement("a");
  link.href = url;
  link.download = "shell-speed-rounds.json";
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
});

draw(makeRound(1), 0);
