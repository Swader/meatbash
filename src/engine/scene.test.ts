import { expect, test } from 'bun:test';
import * as THREE from 'three';
import { ImpactShockwaves } from '../particles/impact-shockwaves';
import { MeatChunks } from '../particles/meat-chunks';
import { createScene } from './scene';

test('all 30 pebbles share one shadow-casting batch with distinct transforms', () => {
  const { scene } = createScene();
  const batches = scene.children.filter((child) => child instanceof THREE.InstancedMesh);
  expect(batches).toHaveLength(1);
  const debris = batches[0];
  expect(debris.castShadow).toBe(true);
  expect(debris.count).toBe(30);
  const matrix = new THREE.Matrix4();
  const positions = new Set<string>();
  for (let i = 0; i < debris.count; i++) {
    debris.getMatrixAt(i, matrix);
    const position = new THREE.Vector3().setFromMatrixPosition(matrix);
    const scale = new THREE.Vector3().setFromMatrixScale(matrix);
    expect(position.y).toBeCloseTo(scale.x * 0.15);
    expect(scale.x).toBeGreaterThan(0);
    expect(scale.y).toBeCloseTo(scale.x);
    expect(scale.z).toBeCloseTo(scale.x);
    positions.add(position.toArray().join(','));
  }
  expect(positions.size).toBe(30);
});

test('fragment shadows need a refresh on movement and the last removal', () => {
  const chunks = new MeatChunks(new THREE.Scene());
  expect(chunks.update(1 / 60)).toBe(false);
  chunks.spawn({ x: 1, y: 1, z: 1 }, 2);
  expect(chunks.update(1 / 60)).toBe(true);
  expect(chunks.update(2)).toBe(true);
  expect(chunks.update(1 / 60)).toBe(false);
});

test('simultaneous shockwaves share vertices but fade independently', () => {
  const scene = new THREE.Scene();
  const waves = new ImpactShockwaves(scene);
  waves.spawn({ x: 1, y: 1, z: 1 });
  waves.update(0.1);
  waves.spawn({ x: 2, y: 1, z: 1 });
  waves.update(0.01);
  const active = scene.children.filter((child) => child.visible && child instanceof THREE.Mesh);
  expect(active).toHaveLength(2);
  const [first, second] = active as THREE.Mesh<THREE.RingGeometry, THREE.MeshBasicMaterial>[];
  expect(first.geometry).toBe(second.geometry);
  expect(first.material.opacity).toBeLessThan(second.material.opacity);
});
