#!/usr/bin/env python3
"""Export LET-NET2's published weights (LET-NET2/weight/letnet2.pth) to the ONNX model the ROS 2 LET-VINS port runs
with ONNX Runtime (let_vins, vio_bringup patch letvins_ros2.patch), in place of the TensorRT engines of the original
VINS code (TensorRT 8.6 / CUDA 11.8, which has no kernels for this laptop's Blackwell GPU, and whose engines are not
shipped).

Why this wrapper: letnet2.pth is the colour network of LET-NET2/interface (3 input channels, 4 head channels). The
authors' own runtimes for it (interface/python/demo.py, interface/cpp_ncnn/tracking.cpp) take a BGR uint8 image, scale
it by 1/255, and use head channels 1..3 after sigmoid * 300, saturated to uint8, as a 3-channel "image" that
cv::calcOpticalFlowPyrLK tracks GFTT corners on; channel 0 is not used. The VINS code was written for a grey variant
of the network (1 input, 3 head channels, "last_model.pth") that is not published, and does the same thing with it:
grey image in, a 3-channel uint8 map out, PyrLK on that map. So the exported model is:
    input  "image":   float32 [1, H, W], a grey image in 0..255 (H, W free: one model for every camera size)
    output "feature": float32 [1, H, W, 3], sigmoid(head[1:4]) * 300 clamped to 0..255, HWC (a CV_32FC3 cv::Mat)
The grey image is fed to the colour network as B = G = R, as the VINS code did (cvtColor GRAY2BGR).

Runs on the host in a Python with torch (the dropd conda env has torch 2.5; ONNX export needs no onnx package):
  ~/miniforge3/envs/dropd/bin/python export_letnet2_onnx.py --weights .../LET-NET2/weight/letnet2.pth \
      --out .../LET-NET2/weight/letnet2_desc.onnx [--check-image some.png --check-out ref.npy]
--check-image also saves torch's output for that image (grey) to --check-out, to compare ONNX Runtime against.
"""
import argparse
import sys

import torch
import torch.nn.functional as F
from torch import nn
from torchvision.models import resnet


class ConvBlock(nn.Module):
    """LET-NET2's ConvBlock (model.py), so the state dict's names match"""

    def __init__(self, in_channels, out_channels):
        super().__init__()
        self.conv1 = resnet.conv3x3(in_channels, out_channels)
        self.bn1 = nn.BatchNorm2d(out_channels)
        self.conv2 = resnet.conv3x3(out_channels, out_channels)
        self.bn2 = nn.BatchNorm2d(out_channels)

    def forward(self, x):
        x = F.relu(self.bn1(self.conv1(x)))
        return F.relu(self.bn2(self.conv2(x)))


class LetNet2Desc(nn.Module):
    """interface/python/demo.py's LETNet (c1 8, c2 16, colour), wrapped as the module docstring says"""

    def __init__(self, c1=8, c2=16):
        super().__init__()
        self.block1 = ConvBlock(3, c1)
        self.conv1 = resnet.conv1x1(c1, c2)
        self.conv_head = resnet.conv1x1(c2, 4)

    def forward(self, gray):  # [1, H, W], 0..255
        x = (gray / 255.0).unsqueeze(1).expand(-1, 3, -1, -1)  # B = G = R
        head = self.conv_head(F.relu(self.conv1(self.block1(x))))
        desc = torch.clamp(torch.sigmoid(head[:, 1:4]) * 300.0, 0.0, 255.0)
        return desc.permute(0, 2, 3, 1).contiguous()  # [1, H, W, 3]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--weights", required=True, help="LET-NET2/weight/letnet2.pth")
    ap.add_argument("--out", required=True, help="the ONNX file to write")
    ap.add_argument("--opset", type=int, default=17)
    ap.add_argument("--check-image", default="", help="an image: its torch output is saved to --check-out")
    ap.add_argument("--check-out", default="", help=".npy for --check-image's output")
    a = ap.parse_args()

    net = LetNet2Desc()
    state = torch.load(a.weights, map_location="cpu", weights_only=True)
    net.load_state_dict(state, strict=True)
    net.eval()
    shapes = {k: tuple(v.shape) for k, v in state.items()}
    if shapes.get("block1.conv1.weight") != (8, 3, 3, 3) or shapes.get("conv_head.weight") != (4, 16, 1, 1):
        sys.exit("export_letnet2_onnx: %s is not the colour LET-NET2 (3 in, 4 head channels): %s" % (a.weights, shapes))

    dummy = torch.rand(1, 480, 640) * 255.0
    with torch.no_grad():
        torch.onnx.export(net, (dummy,), a.out, input_names=["image"], output_names=["feature"], opset_version=a.opset,
                          dynamic_axes={"image": {1: "height", 2: "width"}, "feature": {1: "height", 2: "width"}},
                          do_constant_folding=True, dynamo=False)
    print("export_letnet2_onnx: wrote %s (input image [1,H,W] 0..255 grey, output feature [1,H,W,3] 0..255)" % a.out)

    if a.check_image:
        import cv2
        import numpy as np
        img = cv2.imread(a.check_image, cv2.IMREAD_GRAYSCALE)
        if img is None:
            sys.exit("export_letnet2_onnx: can't read %s" % a.check_image)
        with torch.no_grad():
            out = net(torch.from_numpy(img.astype(np.float32)).unsqueeze(0))[0].numpy()
        np.save(a.check_out, out)
        print("export_letnet2_onnx: torch output for %s (%dx%d) saved to %s, range %.1f..%.1f"
              % (a.check_image, img.shape[1], img.shape[0], a.check_out, out.min(), out.max()))


if __name__ == "__main__":
    main()
