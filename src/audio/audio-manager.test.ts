import { expect, test } from 'bun:test';
import { AudioManager } from './audio-manager';

test('one music stream follows the current screen even when audio loads late', async () => {
  const originals = { Audio: globalThis.Audio, AudioContext: globalThis.AudioContext, fetch: globalThis.fetch };
  const files: string[] = [];
  const effects: number[] = [];
  const node = { connect() {}, gain: { value: 1 } };
  const stream = {
    src: '', ended: false, error: null as MediaError | null,
    onended() {}, onerror() {}, pause() {}, load() {},
    hasAttribute() { return !!this.src; },
    removeAttribute() { this.src = ''; },
    play: () => Promise.resolve(),
  };
  const unlock = Promise.withResolvers<void>();
  const firstPlay = Promise.withResolvers<void>();
  Object.assign(globalThis, {
    Audio: class { constructor() { return stream; } },
    AudioContext: class {
      resume() { return unlock.promise; }
      createGain() { return node; }
      createAnalyser() { return node; }
      createMediaElementSource() { return node; }
      decodeAudioData(data: ArrayBuffer) { return data; }
      createBufferSource() {
        return { ...node, playbackRate: {}, start() { effects.push(1); } };
      }
    },
    fetch: async (url: string) => {
      files.push(url);
      return new Response(new Uint8Array(1));
    },
  });
  try {
    const audio = new AudioManager();
    audio.setMusicContext('menu');
    const ready = audio.init();
    audio.playSfx('jump');
    audio.clearPendingEffects();
    audio.setMusicContext('battle');
    stream.play = () => firstPlay.promise;
    unlock.resolve();
    await ready;
    expect(files.sort()).toEqual(['/sound/jump.mp3', '/sound/land.mp3', '/sound/meaty_punch.mp3', '/sound/miss.mp3']);
    expect(effects).toHaveLength(0);
    audio.playSfx('land');
    expect(effects).toHaveLength(1);
    expect(stream.src).toContain('battle_theme');
    stream.play = () => Promise.resolve();
    audio.setMusicContext('lab');
    firstPlay.reject(new Error('interrupted'));
    await Promise.resolve();
    expect(audio.getCurrentMusicInfo()?.context).toBe('lab');
    const previous = stream.src;
    stream.ended = true;
    stream.onended();
    expect(stream.src).not.toBe(previous);
    expect(stream.src).toContain('lab_theme');
    stream.error = { message: 'simulated failure' } as MediaError;
    stream.onerror();
    expect(audio.getCurrentMusicInfo()).toBeNull();
    audio.stopMusic();
    expect(stream.src).toBe('');
  } finally {
    Object.assign(globalThis, originals);
  }
});
