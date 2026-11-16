import { afterAll, beforeAll, beforeEach, describe, expect, it, vi } from 'vitest';
import { renderProgramTemplate, PROGRAM_MODEL_IDS, getProgramProfile, type ProgramTemplatePoint } from '../src/workspace/program-templates';
import { snapshotSourceTargetRequest, validateSourceTargetExtraction, type SourceTargetMessage, type SourceTargetReply } from '../src/programming/target-extraction-protocol';

const port = { onmessage: null as null | ((event: MessageEvent) => void), replies: [] as SourceTargetReply[], postMessage(reply: SourceTargetReply) { this.replies.push(structuredClone(reply)); } };
beforeAll(async () => { vi.stubGlobal('self', port); await import('../src/programming/target-extraction.worker'); });
beforeEach(() => { port.replies.length = 0; });
afterAll(() => { vi.unstubAllGlobals(); });

function generated(modelId: string): SourceTargetMessage {
  const profile = getProgramProfile(modelId);
  const points: ProgramTemplatePoint[] = ['P002', 'P001'].map((pointName, index) => ({ pointName, pose: { position: [350 + index, 20, 400], orientation: [1, 0, 0, 0] }, joints: [10 + index, 20, -30, 40, -50, 60], configuration: profile.brand === 'ABB' ? [0, 0, 0, 0] : null, speedMmPerSecond: 100 }));
  const source = '\uFEFF' + renderProgramTemplate(modelId, points).code.replace(/\n/g, '\r\n');
  return { requestId: 'extract-source', brand: profile.brand, selection: { source, from: 0, to: source.length, defaultSpeedMmPerSecond: 50 } };
}
function send(request: unknown): SourceTargetReply {
  port.onmessage!({ data: request } as MessageEvent);
  expect(port.replies).toHaveLength(1); return port.replies[0];
}

describe('actual source extraction worker routing', () => {
  it.each(PROGRAM_MODEL_IDS)('extracts the generated %s module with original source offsets and order', modelId => {
    const request = generated(modelId), before = structuredClone(request);
    const reply = send(request);
    expect(reply.requestId).toBe(request.requestId);
    expect(reply.error).toBeUndefined();
    expect(reply.result!.brand).toBe(request.brand);
    const result = validateSourceTargetExtraction(reply.result, snapshotSourceTargetRequest(request));
    expect(result.targets).toHaveLength(2);
    const names = result.targets.map(target => target.name);
    if (request.brand === 'ABB') expect(names).toEqual(['P002', 'P001']);
    else if (request.brand === 'FANUC') expect(names).toEqual(['P[2]', 'P[1]']);
    else expect(names).toEqual(['C00001', 'C00000']);
    for (const target of result.targets) expect(request.selection.source.slice(target.from, target.to)).toMatch(/MoveL|L P\[|MOVL/);
    expect(request).toEqual(before);
  });

  it('returns only an explicit error when a selection contains a partial target statement', () => {
    const request = generated('irb1100-4-0.58');
    const from = request.selection.source.indexOf('MoveL P002');
    const reply = send({ ...request, selection: { ...request.selection, from, to: from + 'MoveL P002'.length } });
    expect(reply.error).toBeTruthy(); expect(reply.result).toBeUndefined();
  });

  it.each([
    { requestId: '' }, { brand: 'KUKA' }, { selection: null },
    { selection: { source: 'MoveL P1;', from: 0, to: 0, defaultSpeedMmPerSecond: 100 } },
    { selection: { source: '中'.repeat(350_000), from: 0, to: 1, defaultSpeedMmPerSecond: 100 } },
  ])('preflights invalid or oversized requests before extraction', patch => {
    const reply = send({ ...generated('irb1100-4-0.58'), ...patch });
    expect(reply.error).toBeTruthy(); expect(reply.result).toBeUndefined();
  });
});
