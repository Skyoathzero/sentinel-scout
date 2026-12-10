#!/usr/bin/env node
import { spawn } from 'node:child_process';
import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

const CHROME = process.env.SENTINEL_CHROME || '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome';
const DEBUG_PORT = 9333;
const PAGE_WIDTH = 1600;
const PAGE_HEIGHT = 900;
const PIXEL_SCALE = 1.2;
const FRAMES_PER_SECOND = 20;
const JPEG_QUALITY = 88;
const SECONDS_AFTER_COMPLETE = 8;
const LONGEST_RECORDING_SECONDS = 900;
const START_ATTEMPTS = 50;
const START_RETRY_MS = 200;

const [viewerUrl, outputPath] = process.argv.slice(2);
if (!viewerUrl || !outputPath) {
  console.error('Usage: record_viewer.mjs <viewer url> <output.mp4>   (stops after the maze is fully explored, or on Ctrl-C)');
  process.exit(2);
}

const sleep = milliseconds => new Promise(resolve => setTimeout(resolve, milliseconds));
const profile = mkdtempSync(join(tmpdir(), 'sentinel-recorder-'));
const chrome = spawn(CHROME, ['--headless=new', '--hide-scrollbars', '--mute-audio', `--remote-debugging-port=${DEBUG_PORT}`,
  `--user-data-dir=${profile}`, `--window-size=${PAGE_WIDTH},${PAGE_HEIGHT}`, viewerUrl], { stdio: 'ignore' });

async function pageTarget() {
  for (let attempt = 0; attempt < START_ATTEMPTS; attempt++) {
    try {
      const targets = await (await fetch(`http://127.0.0.1:${DEBUG_PORT}/json`)).json();
      const page = targets.find(target => target.type === 'page');
      if (page) return page;
    } catch (error) {
      await sleep(START_RETRY_MS);
    }
  }
  throw new Error('Chrome did not open the viewer page');
}

const socket = new WebSocket((await pageTarget()).webSocketDebuggerUrl);
await new Promise((resolve, reject) => { socket.onopen = resolve; socket.onerror = reject; });
const waiting = new Map();
let nextId = 1;
socket.onmessage = event => {
  const message = JSON.parse(event.data);
  if (message.id && waiting.has(message.id)) { waiting.get(message.id)(message.result); waiting.delete(message.id); }
};
const call = (method, params = {}) => new Promise(resolve => {
  const id = nextId++;
  waiting.set(id, resolve);
  socket.send(JSON.stringify({ id, method, params }));
});

await call('Emulation.setDeviceMetricsOverride', { width: PAGE_WIDTH, height: PAGE_HEIGHT, deviceScaleFactor: PIXEL_SCALE, mobile: false });
const encoder = spawn('ffmpeg', ['-y', '-loglevel', 'error', '-f', 'image2pipe', '-use_wallclock_as_timestamps', '1', '-c:v', 'mjpeg', '-i', '-',
  '-vf', `fps=${FRAMES_PER_SECOND}`, '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', outputPath],
  { stdio: ['pipe', 'inherit', 'inherit'] });

let stopping = false;
let completeSince = null;
process.on('SIGINT', () => { stopping = true; });
process.on('SIGTERM', () => { stopping = true; });

async function mazeComplete() {
  try {
    return (await (await fetch(new URL('state', viewerUrl))).json()).complete === true;
  } catch (error) {
    return false;
  }
}

const startedAt = Date.now();
let frames = 0;
while (!stopping) {
  const frameStartedAt = Date.now();
  const shot = await call('Page.captureScreenshot', { format: 'jpeg', quality: JPEG_QUALITY });
  if (shot && shot.data) { encoder.stdin.write(Buffer.from(shot.data, 'base64')); frames++; }
  if (frames % FRAMES_PER_SECOND === 0) {
    if (completeSince === null && await mazeComplete()) completeSince = Date.now();
    if (completeSince !== null && Date.now() - completeSince >= SECONDS_AFTER_COMPLETE * 1000) stopping = true;
    if (Date.now() - startedAt >= LONGEST_RECORDING_SECONDS * 1000) stopping = true;
  }
  await sleep(Math.max(0, 1000 / FRAMES_PER_SECOND - (Date.now() - frameStartedAt)));
}

encoder.stdin.end();
await new Promise(resolve => encoder.on('close', resolve));
socket.close();
chrome.kill();
await sleep(300);
rmSync(profile, { recursive: true, force: true });
console.log(`Recorded ${frames} frames over ${Math.round((Date.now() - startedAt) / 1000)} s to ${outputPath}`);
