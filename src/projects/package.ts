import { AsyncGunzip, gzip } from 'fflate';
import { validateSimulationProject, type SimulationProject } from './schema';

/** An epkg is a gzip-compressed UTF-8 document. Geometry is embedded in the project. */
const PACKAGE_FORMAT = 'emulation-project';
const PACKAGE_VERSION = 1;
const crcTable = Uint32Array.from({ length: 256 }, (_, index) => {
  let value = index;
  for (let bit = 0; bit < 8; bit++) value = value & 1 ? 0xedb88320 ^ (value >>> 1) : value >>> 1;
  return value >>> 0;
});

/** fflate does not verify gzip trailers. Check both CRC32 and ISIZE ourselves. */
async function decompress(bytes: Uint8Array): Promise<Uint8Array<ArrayBuffer>> {
  if (bytes.length < 18) throw new Error('Incomplete gzip');
  const footer = new DataView(bytes.buffer, bytes.byteOffset + bytes.length - 8, 8);
  const expectedCrc = footer.getUint32(0, true), expectedSize = footer.getUint32(4, true);
  return new Promise((resolve, reject) => {
    let size = 0, crc = 0xffffffff;
    const chunks: Uint8Array[] = [];
    // Streaming inflate grows with actual output, never allocating from untrusted ISIZE.
    const stream = new AsyncGunzip((error, chunk, final) => {
      if (error) { reject(error); return; }
      size += chunk.length;
      for (const byte of chunk) crc = crcTable[(crc ^ byte) & 0xff] ^ (crc >>> 8);
      chunks.push(chunk);
      if (!final) return;
      try {
        if (((crc ^ 0xffffffff) >>> 0) !== expectedCrc || (size >>> 0) !== expectedSize) throw new Error('Gzip checksum mismatch');
        const result = new Uint8Array(size);
        let offset = 0;
        for (const part of chunks) { result.set(part, offset); offset += part.length; }
        resolve(result);
      } catch (cause) { reject(cause); }
    });
    // AsyncGunzip transfers its input; keep the caller's buffer intact.
    stream.push(new Uint8Array(bytes), true);
  });
}

export function validateProjectPackageFileName(name: string): void {
  if (!/\.epkg$/i.test(name)) throw new Error('请选择 .epkg 项目包文件。');
}

export function projectPackageFileName(name: string): string {
  let base = name.replace(/[\x00-\x1f\x7f<>:"/\\|?*]/g, '_').trim().replace(/[. ]+$/g, '').replace(/\.epkg$/i, '').replace(/[. ]+$/g, '');
  if (!base || /^\.+$/.test(base)) base = '项目';
  if (/^(?:CON|PRN|AUX|NUL|COM[1-9¹²³]|LPT[1-9¹²³])(?:\.|$)/i.test(base)) base = '_' + base;
  const encoder = new TextEncoder(), characters = [...base];
  while (encoder.encode(characters.join('')).byteLength > 250) characters.pop();
  return characters.join('').replace(/[. ]+$/g, '') + '.epkg';
}

export async function encodeProjectPackage(project: SimulationProject): Promise<Uint8Array<ArrayBuffer>> {
  const valid = validateSimulationProject(project);
  const document = JSON.stringify({ format: PACKAGE_FORMAT, version: PACKAGE_VERSION, project: valid });
  return new Promise((resolve, reject) => {
    gzip(new TextEncoder().encode(document), (error, bytes) => {
      if (error) reject(new Error('项目压缩失败，请重试。', { cause: error }));
      else resolve(new Uint8Array(bytes));
    });
  });
}

export async function decodeProjectPackage(bytes: Uint8Array): Promise<SimulationProject> {
  let raw: unknown;
  try {
    const document = await decompress(bytes);
    raw = JSON.parse(new TextDecoder('utf-8', { fatal: true }).decode(document));
  } catch {
    throw new Error('项目包损坏或不是有效的 .epkg 文件，未导入任何数据。');
  }
  if (!raw || typeof raw !== 'object' || Array.isArray(raw) || !('format' in raw) || raw.format !== PACKAGE_FORMAT) {
    throw new Error('文件不是 emulation 项目包，未导入任何数据。');
  }
  if (!('version' in raw) || raw.version !== PACKAGE_VERSION) {
    throw new Error('不支持此项目包版本，请使用兼容版本的应用打开。');
  }
  if (!('project' in raw)) throw new Error('项目包缺少项目数据，未导入任何数据。');
  return validateSimulationProject(raw.project);
}
