// Run against the local production server after building the release.
import assert from 'node:assert/strict';

const url = `http://127.0.0.1:${process.env.PORT || 34910}/main.js?v=check`;
const bundle = await Bun.file('dist/main.js').bytes();
assert(bundle.length <= 3_200_000, 'Raw JS exceeds the provisional budget');
for (const encoding of ['gzip, deflate, BR', 'identity', 'gzip', 'br;q=0', 'x-br']) {
  const res = await fetch(url, { headers: { 'Accept-Encoding': encoding } });
  assert.equal(res.status, 200);
  assert.equal(res.headers.get('vary'), 'Accept-Encoding');
  assert.match(res.headers.get('content-type') ?? '', /^application\/javascript/);
  if (encoding === 'gzip, deflate, BR') {
    assert.equal(res.headers.get('content-encoding'), 'br');
    const bytes = Number(res.headers.get('content-length'));
    assert(bytes > 0 && bytes <= 1_000_000, 'Compressed JS exceeds the provisional budget');
  } else {
    assert.equal(res.headers.get('content-encoding'), null);
  }
  assert.deepEqual(await res.bytes(), bundle);
}

const partial = await fetch(url, { headers: { 'Accept-Encoding': 'br', Range: 'bytes=0-63' } });
assert.equal(partial.status, 206);
assert.equal(partial.headers.get('content-encoding'), null);
assert.deepEqual(await partial.bytes(), bundle.subarray(0, 64));
