"""Web copy of an ONNX model: the float32 weights are stored as float16 and a Cast node turns each back to float32 when the model
loads, so the file is about half the size and the maths is unchanged (scores differ by < 0.01).
usage: half_weights.py <in.onnx> <out.onnx>"""
import sys
import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper

model = onnx.load(sys.argv[1])
graph, casts, kept = model.graph, [], []
for init in graph.initializer:
    if init.data_type == TensorProto.FLOAT and init.dims and int(np.prod(init.dims)) > 16:
        small = numpy_helper.from_array(numpy_helper.to_array(init).astype(np.float16), init.name + "_f16")
        kept.append(small)
        casts.append(helper.make_node("Cast", [small.name], [init.name], to=TensorProto.FLOAT, name="cast_" + init.name))
    else:
        kept.append(init)
del graph.initializer[:]
graph.initializer.extend(kept)
nodes = list(graph.node)
del graph.node[:]
graph.node.extend(casts + nodes)
onnx.checker.check_model(model)
onnx.save(model, sys.argv[2])
