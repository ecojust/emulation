import { gzipSync, gunzipSync } from 'node:zlib';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { addSourceDocument, createSourceProject, importSourceDocuments, updateSourceText } from '../src/programming/documents';
import { decodeProjectPackage, encodeProjectPackage, projectPackageFileName, validateProjectPackageFileName } from '../src/projects/package';
import { ProjectRepository, type ProjectBackend } from '../src/projects/repository';
import { createSimulationProject, projectSummary, type SimulationProject } from '../src/projects/schema';
import { addReferenceFrame, addToolFrame, createFrameGraph, identityPose, reparentFrameObject } from '../src/workspace/frame-graph';
import { appendSurfacePathPoints, captureProgramPointToPath, createProgramPath, createRobotProgram } from '../src/workspace/program';
import { evaluateSurfaceAnchor } from '../src/surface/validation';

const MODEL = 'irb1100-4-0.58';
const sourceText = '\ufeffMODULE 打磨\r\n    ! 未知语法也必须保留\r\nENDMODULE\r\n';
function populatedProject() {
  const project = createSimulationProject('工位 A', MODEL, 'original', '2026-01-01T00:00:00.000Z');
  project.revision = 9;
  project.thumbnail = 'data:image/png;base64,iVBORw0KGgo=';
  project.scene.camera = { position: [2, 3, 4], target: [0, 0, .5] };
  const surface = {
    id: 'workpiece', name: '工件', revision: 0, visible: false, pose: identityPose(),
    source: { name: '原工件.obj', format: 'obj' as const, unit: 'mm' as const },
    mesh: { positions: [0, 0, 0, 10, 0, 0, 0, 10, 0], normals: [0, 0, 1, 0, 0, 1, 0, 0, 1] },
  };
  project.scene.surfaces = [surface];
  let program = createProgramPath(createRobotProgram(MODEL), '焊接路径', 'path').program;
  program = captureProgramPointToPath(program, 'path', { pose: { position: [12, 23, 34], orientation: [1, 0, 0, 0] }, joints: [0, 20, -30, 0, 40, 0], configuration: [0, 0, 0, 0], speedMmPerSecond: 50 }).program;
  program = { ...program, paths: [{ ...program.paths[0], collision: { robot: true, surfaceIds: ['workpiece', 'deleted-workpiece'] } }] };
  program = createProgramPath(program, '表面路径', 'surface-path').program;
  const anchor = { triangleIndex: 0, barycentric: [.5, .2, .3] as [number, number, number] }, picked = evaluateSurfaceAnchor(surface, anchor);
  program = appendSurfacePathPoints(program, 'surface-path', [{ pose: { position: picked.position, orientation: [1, 0, 0, 0] }, pick: { ...anchor, ...picked, surfaceId: surface.id, surfaceRevision: surface.revision } }], ['surface-point']).program;
  let graph = addReferenceFrame(createFrameGraph(MODEL), { id: 'fixture', localPose: { position: [120, -80, 30], orientation: [1, 0, 0, 0] } }).graph;
  graph = reparentFrameObject(graph, { kind: 'path', id: 'path' }, { kind: 'frame', id: 'fixture' });
  graph = addToolFrame(graph, { id: 'tool', localPose: identityPose() }).graph;
  project.scene.models[MODEL] = { robotPresent: true, joints: [0, 20, -30, 0, 40, 0], graph, program };
  const saved = importSourceDocuments(createSourceProject(MODEL), [{ name: 'main.mod', text: sourceText }], () => 'source');
  project.sources[MODEL] = updateSourceText(saved, 'source', sourceText + '! new draft\n');
  project.sources['yaskawa-gp7'] = addSourceDocument(createSourceProject('yaskawa-gp7'), 'old.jbi', '/JOB\n//NAME OLD\n');
  return project;
}
function rawPackage(project: unknown, overrides: Record<string, unknown> = {}) {
  return gzipSync(JSON.stringify({ format: 'emulation-project', version: 1, project, ...overrides }));
}
class MemoryBackend implements ProjectBackend {
  rows = new Map<string, SimulationProject>();
  list = async () => [...this.rows.values()].map(projectSummary);
  read = async (id: string) => structuredClone(this.rows.get(id) ?? null);
  migrated = async () => true;
  importLegacyOnce = async () => {};
  async change(id: string, update: (current: unknown | null) => SimulationProject | null) {
    const next = update(structuredClone(this.rows.get(id) ?? null));
    if (next) this.rows.set(id, structuredClone(next)); else this.rows.delete(id);
    return next;
  }
}
afterEach(() => vi.restoreAllMocks());

describe('.epkg project packages', () => {
  it('roundtrips complete geometry, surface anchors, paths, references, sources and cover independently of files', async () => {
    const original = populatedProject(), before = structuredClone(original);
    const bytes = await encodeProjectPackage(original), envelope = JSON.parse(gunzipSync(bytes).toString('utf8'));
    expect(envelope.format).toBe('emulation-project'); expect(envelope.version).toBe(1);
    expect(envelope.project).toEqual(original);
    const decoded = await decodeProjectPackage(bytes);
    expect(decoded).toEqual(original); expect(original).toEqual(before);
    expect(decoded.sources[MODEL].files[0].savedSource?.text).toBe(sourceText);
    expect(decoded.sources[MODEL].files[0].dirty).toBe(true);
    decoded.scene.surfaces![0].mesh.positions[0] = 99;
    expect(original.scene.surfaces![0].mesh.positions[0]).toBe(0);
  });
  it('rejects non-packages, truncated or CRC-damaged gzip, invalid JSON and invalid UTF-8', async () => {
    const bytes = await encodeProjectPackage(populatedProject());
    const corrupt = bytes.slice(); corrupt[corrupt.length - 8] ^= 1;
    const oversized = bytes.slice(); oversized.fill(0xff, oversized.length - 4); // Must not allocate from untrusted ISIZE.
    for (const bad of [new Uint8Array(), new TextEncoder().encode('{}'), bytes.subarray(0, bytes.length - 1), corrupt, oversized, gzipSync('{'), gzipSync(new Uint8Array([0xff]))]) {
      await expect(decodeProjectPackage(bad)).rejects.toThrow(/损坏/);
    }
  });
  it('rejects unrelated archives, unsupported package versions and malformed project documents', async () => {
    const project = populatedProject();
    await expect(decodeProjectPackage(rawPackage(project, { format: 'another-project' }))).rejects.toThrow(/不是/);
    for (const version of [0, 2, '1', null]) await expect(decodeProjectPackage(rawPackage(project, { version }))).rejects.toThrow(/版本/);
    await expect(decodeProjectPackage(gzipSync(JSON.stringify({ format: 'emulation-project', version: 1 })))).rejects.toThrow(/缺少/);
    await expect(decodeProjectPackage(rawPackage({ ...project, schemaVersion: 3 }))).rejects.toThrow(/版本/);
    const invalid = structuredClone(project); invalid.scene.surfaces![0].mesh.positions[0] = NaN;
    await expect(decodeProjectPackage(rawPackage(invalid))).rejects.toThrow();
    await expect(encodeProjectPackage(invalid)).rejects.toThrow();
  });
  it('reads legacy project schema inside the versioned package and writes only schema 2', async () => {
    const project = createSimulationProject('旧项目', MODEL), old = { ...project, schemaVersion: 1 };
    delete old.scene.surfaces;
    const loaded = await decodeProjectPackage(rawPackage(old));
    expect(loaded.schemaVersion).toBe(2); expect(loaded.scene.surfaces).toEqual([]);
    const exported = JSON.parse(gunzipSync(await encodeProjectPackage(loaded)).toString('utf8'));
    expect(exported.project.schemaVersion).toBe(2); expect(old.schemaVersion).toBe(1);
  });
  it('generates portable Unicode file names and requires the epkg extension', () => {
    expect(projectPackageFileName('工位 A')).toBe('工位 A.epkg');
    expect(projectPackageFileName('工位.EPKG')).toBe('工位.epkg');
    expect(projectPackageFileName('CON')).toBe('_CON.epkg');
    expect(projectPackageFileName('CON .epkg')).toBe('_CON.epkg');
    expect(projectPackageFileName('LPT¹')).toBe('_LPT¹.epkg');
    expect(projectPackageFileName('..')).toBe('项目.epkg');
    expect(projectPackageFileName('../路径\\工件:*?"<>| ')).not.toMatch(/[\\/:*?"<>|]/);
    expect(new TextEncoder().encode(projectPackageFileName('🤖'.repeat(80))).length).toBeLessThanOrEqual(255);
    expect(() => validateProjectPackageFileName('工位.EPKG')).not.toThrow();
    for (const name of ['工位.zip', '工位.epkg.json', 'epkg', '工位.epkg ']) expect(() => validateProjectPackageFileName(name)).toThrow(/epkg/);
  });
  it('imports the same package twice with fresh identities and leaves existing projects unchanged', async () => {
    const backend = new MemoryBackend(), repository = new ProjectRepository(backend), original = populatedProject();
    backend.rows.set(original.id, structuredClone(original));
    const decoded = await decodeProjectPackage(await encodeProjectPackage(original));
    const first = await repository.importProject(decoded), second = await repository.importProject(decoded);
    expect(new Set([original.id, first.id, second.id]).size).toBe(3);
    expect(await repository.load(original.id)).toEqual(original);
    for (const copy of [first, second]) {
      expect(copy).toEqual({ ...original, id: copy.id, revision: 0, createdAt: copy.createdAt, updatedAt: copy.createdAt });
      expect(copy.createdAt).not.toBe(original.createdAt);
      expect(await repository.load(copy.id)).toEqual(copy);
    }
    await repository.rename(first.id, '独立副本');
    expect((await repository.load(second.id)).name).toBe(original.name);
    expect(await repository.load(original.id)).toEqual(original);
    expect(await repository.list()).toHaveLength(3);
  });
  it('fails without overwriting or partially importing on ID collision, invalid contents or backend failure', async () => {
    const backend = new MemoryBackend(), repository = new ProjectRepository(backend), original = populatedProject();
    backend.rows.set(original.id, structuredClone(original));
    vi.spyOn(crypto, 'randomUUID').mockReturnValue(original.id as `${string}-${string}-${string}-${string}-${string}`);
    await expect(repository.importProject(original)).rejects.toThrow(/未覆盖/);
    await expect(repository.importProject({ ...original, sources: null })).rejects.toThrow();
    vi.restoreAllMocks();
    vi.spyOn(backend, 'change').mockRejectedValue(new Error('storage unavailable'));
    await expect(repository.importProject(original)).rejects.toThrow('storage unavailable');
    expect([...backend.rows.values()]).toEqual([original]);
  });
});
