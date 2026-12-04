import assert from 'node:assert/strict';
import { mock, test } from 'node:test';
import { downloadExampleScenesFolder } from './src/mujocoUtils.js';

test('limits concurrent scene downloads through response body reads', async () => {
  let active = 0;
  let peak = 0;
  const files = new Map();
  const directories = new Set(['/working']);
  mock.method(globalThis, 'fetch', async (url) => {
    active++;
    peak = Math.max(peak, active);
    return {
      ok: true,
      async text() {
        await new Promise(setImmediate);
        active--;
        return url;
      },
      async arrayBuffer() {
        await new Promise(setImmediate);
        active--;
        return Uint8Array.of(42).buffer;
      },
    };
  });
  try {
    await downloadExampleScenesFolder({ FS: {
      analyzePath: (path) => ({ exists: directories.has(path) }),
      mkdir: (path) => directories.add(path),
      writeFile: (path, contents) => files.set(path, contents),
    } });
    assert.ok(peak > 1 && peak <= 5, `expected up to 5 concurrent downloads, saw ${peak}`);
    assert.equal(active, 0);
    assert.equal(files.get('/working/22_humanoids.xml'), './assets/scenes/22_humanoids.xml');
    assert.deepEqual(files.get('/working/mug.png'), Uint8Array.of(42));
    assert.ok(directories.has('/working/shadow_hand/assets'));
  } finally {
    mock.restoreAll();
  }
});

test('reports the asset path for HTTP errors', async () => {
  mock.method(globalThis, 'fetch', async () => new Response('Not found', { status: 404 }));
  try {
    await assert.rejects(downloadExampleScenesFolder({}), /22_humanoids\.xml.*HTTP 404/);
  } finally {
    mock.restoreAll();
  }
});

test('aborts active requests when a response body stalls', async () => {
  const { setTimeout: realSetTimeout } = globalThis;
  let aborted = 0;
  let started = 0;
  const stall = (signal) => new Promise((_, reject) => {
    signal?.addEventListener('abort', () => {
      aborted++;
      reject(signal.reason);
    }, { once: true });
  });
  mock.method(globalThis, 'setTimeout', (handler) => realSetTimeout(handler, 5));
  mock.method(globalThis, 'fetch', async (_url, { signal } = {}) => {
    if (++started === 1) {
      return { ok: true, text: () => stall(signal) };
    }
    return stall(signal);
  });
  let watchdog;
  try {
    const deadline = new Promise((_, reject) => {
      watchdog = realSetTimeout(() => reject(new Error('download did not settle')), 200);
    });
    await assert.rejects(
      Promise.race([downloadExampleScenesFolder({}), deadline]),
      /Timed out downloading scene asset .*22_humanoids\.xml/,
    );
    assert.equal(started, 5);
    assert.equal(aborted, started);
  } finally {
    clearTimeout(watchdog);
    mock.restoreAll();
  }
});
