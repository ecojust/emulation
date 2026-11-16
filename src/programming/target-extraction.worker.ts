import { extractSourceTargets } from './target-extraction';
import type { SourceTargetMessage, SourceTargetReply } from './target-extraction-protocol';

self.onmessage = (event: MessageEvent<SourceTargetMessage>) => {
  const request = event.data;
  const reply: SourceTargetReply = { requestId: request?.requestId };
  try {
    if (typeof request?.requestId !== 'string' || !request.requestId || request.requestId.length > 128) throw new Error('目标提取请求标识无效。');
    self.postMessage({ ...reply, result: extractSourceTargets(request) });
  } catch (error) { self.postMessage({ ...reply, error: error instanceof Error ? error.message : '目标提取失败。' }); }
};
