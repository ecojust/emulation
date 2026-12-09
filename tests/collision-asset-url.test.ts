import { describe, expect, it } from 'vitest';
import { collisionModelAssetUrl } from '../src/robot/collision-mesh';

describe('verified robot asset URLs in page and Worker bundles', () => {
  it('resolves a production Worker beside public models, not inside assets', () => {
    expect(collisionModelAssetUrl('irb1100-4-0.58', 'base_link', 'http://127.0.0.1:4173/assets/path-collision.worker-hash.js', true))
      .toBe('http://127.0.0.1:4173/models/irb1100-4-0.58/base_link.stl');
  });
  it('preserves a nested deployment base for production page chunks and both collision workers', () => {
    for (const file of ['index-hash.js', 'collision.worker-hash.js', 'path-collision.worker-hash.js']) {
      expect(collisionModelAssetUrl('irb1100-4-0.475', 'link_6', `https://example.test/emulation/assets/${file}`, true))
        .toBe('https://example.test/emulation/models/irb1100-4-0.475/link_6.stl');
    }
  });
  it('resolves Vite development source modules including their update query', () => {
    expect(collisionModelAssetUrl('irb1100-4-0.58', 'base_link', 'http://localhost:5173/src/robot/collision-mesh.ts?t=123', false))
      .toBe('http://localhost:5173/models/irb1100-4-0.58/base_link.stl');
    expect(collisionModelAssetUrl('irb1100-4-0.58', 'base_link', 'http://localhost:5173/emulation/src/robot/collision-mesh.ts', false))
      .toBe('http://localhost:5173/emulation/models/irb1100-4-0.58/base_link.stl');
  });
});
