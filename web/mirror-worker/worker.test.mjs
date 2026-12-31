// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

import assert from 'node:assert/strict';
import test from 'node:test';
import worker from './worker.js';

test('forwards desktop and Android release requests only for OnAir', async t => {
  const upstream = t.mock.method(globalThis, 'fetch', async () => new Response('release'));
  const request = url => new Request('https://mirror.example/' + encodeURIComponent(url));
  for (const url of [
    'https://api.github.com/repos/adswill/OnAir-SDR/releases?per_page=12',
    'https://api.github.com/repos/adswill/OnAir-SDR/releases/latest',
    'https://github.com/adswill/OnAir-SDR/releases/download/v5.8/SHA256SUMS',
    'https://api.github.com/repos/adswill/OnAir/releases?per_page=12',
  ]) {
    assert.equal((await worker.fetch(request(url))).status, 200);
    assert.equal(upstream.mock.calls.at(-1).arguments[0], url);
  }
  assert.equal((await worker.fetch(request('https://api.github.com/repos/another/OnAir-SDR/releases/latest'))).status, 403);
  assert.equal(upstream.mock.callCount(), 4);
});
