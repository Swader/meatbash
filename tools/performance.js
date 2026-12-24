// Inject before main.js on a dedicated local test page. See docs/PERFORMANCE.md.
// Count submitted work. Do not interpret manual steps as display frames.
(() => {
  window.advanceTime = () => {};
  let draws = 0, buffers = 0, textures = 0, decoded = 0;
  let musicReady = 0;
  const glApi = WebGL2RenderingContext.prototype;
  for (const name of [
    'drawElements', 'drawArrays', 'drawElementsInstanced', 'drawArraysInstanced',
    'createBuffer', 'deleteBuffer', 'createTexture', 'deleteTexture',
  ]) {
    const original = glApi[name];
    glApi[name] = function (...args) {
      if (name.startsWith('draw')) draws++;
      if (name.endsWith('Buffer')) buffers += name.startsWith('create') ? 1 : -1;
      if (name.endsWith('Texture')) textures += name.startsWith('create') ? 1 : -1;
      return original.apply(this, args);
    };
  }

  // Decode real local effects and wait for media readiness without making sound.
  const decode = AudioContext.prototype.decodeAudioData;
  AudioContext.prototype.decodeAudioData = async function (data) {
    const buffer = await decode.call(this, data);
    decoded += buffer.length * buffer.numberOfChannels * 4;
    return buffer;
  };
  AudioBufferSourceNode.prototype.start = function () {
    if (this.buffer.duration > 60) musicReady = performance.now();
  };
  HTMLMediaElement.prototype.play = function () {
    this.addEventListener('canplay', () => { musicReady = performance.now(); }, { once: true });
    this.preload = 'auto';
    this.load();
    return Promise.resolve();
  };

  let seed = 123456;
  const random = () => (seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0) / 4294967296;
  Math.random = random;
  const wait = ms => new Promise(resolve => setTimeout(resolve, ms));
  const key = (key, down) => dispatchEvent(new KeyboardEvent(down ? 'keydown' : 'keyup', { key }));
  const counts = () => [buffers, textures, window.__physics.world.bodies.len()];
  const state = () => JSON.parse(window.render_game_to_text());

  window.measureMeatbash = async () => {
    if (document.hidden || state().screen !== 'HOME') throw Error('Use a visible, fresh HOME screen');
    const bot = [...document.querySelectorAll('button')].find(el => el.textContent === 'BASH BOT');
    const gl = document.querySelector('#game-canvas').getContext('webgl2');
    let mutations = 0;
    const observer = new MutationObserver(records => { mutations += records.length; });
    observer.observe(document.querySelector('#mb-hud'), { childList: true, subtree: true });

    async function step(n) {
      const samples = [];
      mutations = 0;
      for (let i = 0; i < n; i++) {
        draws = 0;
        await window.advanceTime(1000 / 60);
        samples.push(draws);
        if (i % 8 === 7) await wait(0);
      }
      samples.sort((a, b) => a - b);
      return { medianDraws: samples[Math.floor(n / 2)], mutations };
    }

    async function enter() {
      bot.click();
      const deadline = performance.now() + 30000;
      while (!window.__getPlayer()) {
        if (performance.now() > deadline) throw Error('Match entry timed out');
        await wait(4);
      }
    }

    const home = await step(60);
    Math.random = () => 0.1; // Pin the first opponent across audio initialization orders.
    const start = performance.now();
    await enter();
    Math.random = random;
    seed = 123456;
    await step(1);
    gl.readPixels(0, 0, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, new Uint8Array(4));
    const firstArenaMs = Math.round(performance.now() - start);
    const countdown = await step(120);
    await step(66);
    key('j', true);
    const fight = await step(90);
    const { opponent, player } = state();
    while (!musicReady && performance.now() - start < 10000) await wait(20);
    const { music } = state();
    const readyMs = musicReady ? Math.round(musicReady - start) : null;
    key('k', true);
    await step(1);
    key('k', false);
    key('j', false);
    const exits = [];
    for (let i = 0; i < 9; i++) {
      if (i) {
        await enter();
        await step(2);
      }
      key('Escape', true);
      key('Escape', false);
      await step(2);
      exits.push(counts());
    }
    observer.disconnect();
    const stable = exits.every(row => row.every((x, i) => x === exits[0][i]));
    const ok = stable && home.medianDraws <= 20 && fight.medianDraws <= 135 &&
      countdown.mutations < 10 && decoded < 4000000 && readyMs !== null &&
      player.attack.state === 'HELD' && opponent.name === 'Stomper' && music?.context === 'battle' &&
      !window.__physicsStepErrors && !gl.getError() && state().screen === 'HOME';
    return { ok, home, countdown, fight, firstArenaMs, readyMs, decoded, exits };
  };
})();
