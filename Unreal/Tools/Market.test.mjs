import test from 'node:test'
import assert from 'node:assert/strict'
import { execFileSync } from 'node:child_process'
import { mkdtempSync, writeFileSync, unlinkSync, rmdirSync } from 'node:fs'
import { tmpdir } from 'node:os'
import { join } from 'node:path'
import { fileURLToPath } from 'node:url'

const market = fileURLToPath(new URL('./Market.mjs', import.meta.url))
const release = '[2026.12.28-15.01.55:981][306]LogTemp: Display: Water released at 1020 702 with 89.00 cubic metres'
const log = Array.from({length:132}, (_, i) =>
  'Market sample end='+(229+i)+' wall=50 solve=21 collect=1 overlap=5 skin=6 contact=4 mesh=2 proxies=900 points=10000 spans=1\n'+
  'Market phases end='+(229+i)+' water=0.1 slide=3').join('\n')+
  '\nStreet failure 132 frames 20.00 fps, median 50.00 ms, p95 50.00 ms, p99 50.00 ms, worst 50.00 ms'

function run(...cases) {
  const dir = mkdtempSync(join(tmpdir(), 'Market-'))
  const files = cases.map((s, i) => {
    const file = join(dir, i+'.log')
    writeFileSync(file, s)
    return file
  })
  try {
    return execFileSync(process.execPath, [market, ...files], {encoding:'utf8', stdio:'pipe'})
  } finally {
    for (const file of files) unlinkSync(file)
    rmdirSync(dir)
  }
}

test('Market keeps flooded and dry runs separate even with identical times', () => {
  const output = run(log, release+'\n'+log, log)
  assert.match(output, /No release recorded.*2 runs.*50.00 ms/)
  assert.match(output, /Water released.*1 run\b.*50.00 ms/)
  assert.match(output, /First release at frame 306/)
})

test('scene publication stays inside the same contact samples', () => {
  const film = log.replaceAll('slide=3','slide=3 proxy=1.5')
  assert.match(run(film), /inside contact, mean 1.50 ms, mean on slowest 5% of frames 1.50 ms/)
  assert.doesNotMatch(run(log), /scene publication/)
  for (const damaged of ['', 'proxy=-1', 'proxy=4.5']) {
    assert.throws(() => run(film.replace('proxy=1.5',damaged)), /inconsistent scene publication/)
  }
})

test('Market never classifies an incomplete recording as dry', () => {
  assert.throws(() => run(log.replace('phases end=301', 'missing end=301')), /Missing frame data/)
  assert.throws(() => run(log.replace('p95 50', 'p95 51')), /disagree/)
})
