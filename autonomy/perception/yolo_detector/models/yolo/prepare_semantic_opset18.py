#!/usr/bin/env python3
"""Prepare the checked YOLO26 semantic graph once; inference remains C++."""

import argparse
import hashlib
from pathlib import Path

import onnx
from onnx import TensorProto


SOURCE_SHA256 = '7b3881f57103a42a14c40737885346f3349fa0387c9a4ecaa3cc348b3c0c4e9d'
OUTPUT_SHA256 = '910367372671624247eadc062873598ffb805fcb945e9e0fbcf9aac4da24dca7'


def convert(original: bytes) -> bytes:
    if hashlib.sha256(original).hexdigest() != SOURCE_SHA256:
        raise ValueError('Input is not the pinned yolo26n-sem.onnx; no conversion performed.')
    model = onnx.load_model_from_string(original)
    if [(op.domain, op.version) for op in model.opset_import] != [('', 20)]:
        raise ValueError('Expected the pinned default-domain opset 20 graph.')

    # In this graph the changed schemas from 18 through 20 are compatible:
    # Resize uses only spatial scales, no axes or antialias attributes;
    # Reshape uses allowzero=0 and Cast only converts ArgMax to uint8.
    # The hash locks this operation to that one audited graph. It is not a
    # general ONNX downgrade. Nodes, tensors, weights and metadata are intact.
    model.opset_import[0].version = 18
    onnx.checker.check_model(model, full_check=True)
    output, = model.graph.output
    if output.name != 'output0' or output.type.tensor_type.elem_type != TensorProto.UINT8:
        raise ValueError('Unexpected semantic output contract.')
    result = model.SerializeToString(deterministic=True)
    if hashlib.sha256(result).hexdigest() != OUTPUT_SHA256:
        raise ValueError('Export hash differs from the validated compatibility graph.')
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('original', type=Path, help='Pinned official yolo26n-sem.onnx')
    parser.add_argument('output', type=Path, help='New yolo26n-sem-opset18.onnx file')
    args = parser.parse_args()
    try:
        result = convert(args.original.read_bytes())
        with args.output.open('xb') as out:
            out.write(result)
    except (OSError, ValueError, onnx.checker.ValidationError) as err:
        parser.error(str(err))
    print(f'{OUTPUT_SHA256}  {args.output}')


if __name__ == '__main__':
    main()
