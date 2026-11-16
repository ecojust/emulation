import { extractRapidTargets } from './rapid-target-extraction';
import { extractFanucTargets, extractInformTargets } from './generic-target-extraction';
import { snapshotSourceTargetRequest, validateSourceTargetExtraction, type SourceTargetRequest } from './target-extraction-protocol';
import type { SourceTargetExtraction } from './target-extraction-types';

export function extractSourceTargets(request: SourceTargetRequest): SourceTargetExtraction {
  const snapshot = snapshotSourceTargetRequest(request);
  const result = snapshot.brand === 'ABB' ? extractRapidTargets(snapshot.selection)
    : snapshot.brand === 'FANUC' ? extractFanucTargets(snapshot.selection) : extractInformTargets(snapshot.selection);
  return validateSourceTargetExtraction({ ...result, notices: [...result.notices,
    '仅提取静态目标点；新Path默认使用直线运动，不执行源程序控制流，也不保留原指令的运动类型。',
  ] }, snapshot);
}
