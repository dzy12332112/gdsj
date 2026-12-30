"""Build on the target GPU. Never replace the installed engine on a failed test."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def current(root=ROOT):
    try:
        record = json.loads((root/'engine.json').read_text(encoding='utf8'))
        expected = json.loads((root/'model.json').read_text(encoding='utf8'))
        return (record['onnx_sha256'] == expected['onnx_sha256'] == digest(root/'chess.onnx')
                and record['engine_sha256'] == digest(root/'chess.engine'))
    except (OSError, KeyError, ValueError):
        return False


def compile_model(dest, workspace, fp32):
    import tensorrt as trt
    if not trt.__version__.startswith('8.'):
        raise RuntimeError('Use JetPack with TensorRT 8, detected '+trt.__version__)
    logger = trt.Logger(trt.Logger.WARNING)
    builder = trt.Builder(logger)
    net = builder.create_network(1 << int(trt.NetworkDefinitionCreationFlag.EXPLICIT_BATCH))
    parser = trt.OnnxParser(net, logger)
    if not parser.parse((ROOT/'chess.onnx').read_bytes()):
        raise RuntimeError('ONNX import failed\n'+'\n'.join(
            str(parser.get_error(i)) for i in range(parser.num_errors)))
    config = builder.create_builder_config()
    config.max_workspace_size = workspace*1024*1024
    half = builder.platform_has_fast_fp16 and not fp32
    if half:
        config.set_flag(trt.BuilderFlag.FP16)
    print('TensorRT %s  FP16=%s  workspace=%d MiB' %
          (trt.__version__, half, workspace), flush=True)
    plan = builder.build_serialized_network(net, config)
    if not plan:
        raise RuntimeError('TensorRT build failed. Check free RAM and parser diagnostics.')
    dest.write_bytes(bytes(plan))


def install(workspace=512, fp32=False):
    with tempfile.TemporaryDirectory(dir=str(ROOT)) as tmp:
        pending = Path(tmp)/'candidate.engine'
        # Let the builder process release all GPU/host memory before validation.
        cmd = [sys.executable, '-B', str(Path(__file__).resolve()), '--output', str(pending),
               '--workspace', str(workspace)]
        subprocess.check_call(cmd+(['--fp32'] if fp32 else []))
        subprocess.check_call([sys.executable, '-B', str(ROOT/'doctor.py'),
                               '--model', str(pending)])
        info = json.loads((ROOT/'model.json').read_text(encoding='utf8'))
        if digest(ROOT/'chess.onnx') != info['onnx_sha256']:
            raise ValueError('Wrong ONNX for model.json, re-export or restore the package')
        info['engine_sha256'] = digest(pending)
        metadata = Path(tmp)/'engine.json'
        metadata.write_text(json.dumps(info, indent=2)+'\n', encoding='utf8')
        pending.replace(ROOT/'chess.engine')
        metadata.replace(ROOT/'engine.json')
    print('Installed', ROOT/'chess.engine')


if __name__ == '__main__':
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('--workspace', type=int, default=512, help='Builder workspace in MiB')
    args.add_argument('--fp32', action='store_true')
    args.add_argument('--current', action='store_true')
    args.add_argument('--output', type=Path, help=argparse.SUPPRESS)
    opts = args.parse_args()
    if opts.current:
        sys.exit(0 if current() else 1)
    if not 64 <= opts.workspace <= 2048:
        args.error('Use 64..2048 MiB')
    if opts.output:
        if opts.output.exists() or opts.output.name != 'candidate.engine':
            args.error('Invalid staging path')
        compile_model(opts.output, opts.workspace, opts.fp32)
    else:
        install(opts.workspace, opts.fp32)
