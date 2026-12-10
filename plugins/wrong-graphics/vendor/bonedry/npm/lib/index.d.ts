export interface BoneDryArtifact {
  path: string;
  bytes: Uint8Array;
}

export interface BoneDryEvalResult {
  links: number;
  joints: number;
  loops: number;
  total_mass_kg: number;
  clip_name?: string;
  clip_frames?: number;
  max_loop_residual_m?: number;
  exported?: string[];
  lint?: {
    issues: Array<{
      severity: "error" | "warning";
      code: string;
      message: string;
      time_range?: [number, number];
      links: string[];
      contact_point?: [number, number, number];
    }>;
    collisions: unknown[];
    max_ldlj?: number;
  };
}

export interface BoneDryCallResponse<T = unknown> {
  resp: {
    ok: boolean;
    result?: T;
    text?: string;
    error?: string;
  };
  artifacts: BoneDryArtifact[];
}

export interface BoneDryWasmRuntime {
  mountFile(virtualPath: string, data: Uint8Array | ArrayBufferLike): void;
  autoMountFromCode(code: string, baseDir?: string): void;
  callJson<T = unknown>(reqObj: Record<string, unknown>): BoneDryCallResponse<T>;
  writeArtifactsToDisk(artifacts: BoneDryArtifact[], baseDir?: string): void;
}

export function createBoneDryWasm(wasmPath?: string): Promise<BoneDryWasmRuntime>;

export interface EvalPipeOptions {
  strict?: boolean;
  out?: string[];
  files?: Record<string, Uint8Array>;
  wasmPath?: string;
}

export function evalPipe(
  code: string,
  options?: EvalPipeOptions
): Promise<{ result: BoneDryEvalResult; artifacts: BoneDryArtifact[] }>;
