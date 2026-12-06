#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
生成场景视觉资产（W3 一次性运行）：
  meshes/charuco_5x5.png      ChArUco 5x5 贴图（DICT_5X5_250，方格 0.05m，marker 0.0375m）
  meshes/marker_{1,2,3}.png   物体顶面 ArUco 贴图（DICT_4X4_50，物理 0.044m）
  meshes/board.dae            标定板模型（0.26m 薄板，顶面带贴图）
  meshes/marker_cube_{i}.dae  物体立方体（0.06m，顶面带贴图）

用法：
  cd ~/ur5-vision-grasp
  python3 src/ur5_vision_workcell/scripts/gen_assets.py           # 正常生成
  python3 ... gen_assets.py --flip-v                              # 若重投影误差大且怀疑纹理上下颠倒，加此参数重生成

依赖：apt 的 python3-opencv（4.5.4，含 aruco）。不要 pip 装 opencv！
"""
import argparse
import os

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MESH_DIR = os.path.normpath(os.path.join(HERE, "..", "meshes"))

BOARD = dict(sx=5, sy=5, square=0.05, marker=0.0375, dict_name=cv2.aruco.DICT_5X5_250)
OBJ_MARKER_SIZE = 0.044           # 物体顶面 ArUco 物理边长（m）
PLATE = 0.26                      # 标定板薄板边长（m）
PLATE_TH = 0.006
CUBE = 0.06

# 贴图分辨率：板 1300px 覆盖 0.26m → 5000 px/m（边缘留 25px 白边=0.005m）
PLATE_PX = 1300
PLATE_MARGIN_PX = 25
CUBE_PX = 640                     # 640px 覆盖 0.06m


def make_charuco_png():
    d = cv2.aruco.Dictionary_get(BOARD["dict_name"])
    b = cv2.aruco.CharucoBoard_create(BOARD["sx"], BOARD["sy"], BOARD["square"], BOARD["marker"], d)
    board_px = int(BOARD["square"] * BOARD["sx"] * (PLATE_PX / PLATE))  # 1250
    try:
        img = b.generateImage((board_px, board_px), marginSize=0, borderBits=1)
    except AttributeError:  # 兼容更老 API
        img = b.draw((board_px, board_px))
    if img.ndim == 2:
        img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    canvas = np.full((PLATE_PX, PLATE_PX, 3), 255, np.uint8)
    m = PLATE_MARGIN_PX
    canvas[m:m + board_px, m:m + board_px] = img
    canvas = cv2.rectangle(canvas, (0, 0), (PLATE_PX - 1, PLATE_PX - 1), (0, 0, 0), 4)
    out = os.path.join(MESH_DIR, "charuco_5x5.png")
    cv2.imwrite(out, canvas)
    print("wrote", out)


def make_marker_pngs():
    d = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
    for mid in (1, 2, 3):
        marker = cv2.aruco.drawMarker(d, mid, 400)
        if marker.ndim == 2:
            marker = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
        canvas = np.full((CUBE_PX, CUBE_PX, 3), 255, np.uint8)
        canvas = cv2.rectangle(canvas, (10, 10), (CUBE_PX - 11, CUBE_PX - 11), (0, 0, 0), 6)
        off = (CUBE_PX - 400) // 2
        canvas[off:off + 400, off:off + 400] = marker
        out = os.path.join(MESH_DIR, f"marker_{mid}.png")
        cv2.imwrite(out, canvas)
        print("wrote", out)


def make_box_dae(path, sx, sy, sz, texture_file, flip_v=False):
    """
    生成带贴图顶面的立方体 DAE（Collada 1.4.1）。
    UV 约定：OpenGL 下 v=0 在图像底部；图像顶部 ↔ 几何 -y（与 aruco 板 y 向下约定一致）。
    若 Gazebo/RViz 里贴图上下颠倒（表现为 PnP 重投影误差大但角点正常）→ 用 --flip-v 重生成。
    """
    x, y, z = sx / 2.0, sy / 2.0, sz / 2.0
    # 顶点 0-7：普通灰面；8-11：顶面带 UV
    verts = [
        (-x, -y, -z), (x, -y, -z), (x, y, -z), (-x, y, -z),
        (-x, -y, z), (x, -y, z), (x, y, z), (-x, y, z),
    ]
    top_uv = [(0, 1), (1, 1), (1, 0), (0, 0)]
    if flip_v:
        top_uv = [(u, 1 - v) for (u, v) in top_uv]
    all_pos = verts + verts[4:8]
    uv_arr = [(0, 0)] * 8 + top_uv

    gray_tris = [(0, 2, 1), (0, 3, 2),           # 底面
                 (1, 2, 6), (1, 6, 5),           # +x
                 (0, 7, 3), (0, 4, 7),           # -x
                 (3, 6, 2), (3, 7, 6),           # +y
                 (0, 1, 5), (0, 5, 4)]           # -y
    top_tris = [(8, 9, 10), (8, 10, 11)]

    def p_of(tris):
        return " ".join(f"{v} {v}" for t in tris for v in t)

    pos_txt = " ".join(f"{v:.5f}" for p in all_pos for v in p)
    uv_txt = " ".join(f"{u:.4f} {v:.4f}" for (u, v) in uv_arr)

    dae = f"""<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>
    <contributor><authoring_tool>ur5_vision_workcell/gen_assets.py</authoring_tool></contributor>
    <unit name="meter" meter="1"/>
    <up_axis>z_up</up_axis>
  </asset>
  <library_images>
    <image id="tex_img" name="tex_img"><init_from>{texture_file}</init_from></image>
  </library_images>
  <library_effects>
    <effect id="fx_tex">
      <profile_COMMON>
        <newparam sid="tex_sampler"><sampler2D><source>tex_img</source></sampler2D></newparam>
        <technique sid="common">
          <lambert>
            <diffuse><texture texture="tex_sampler" texcoord="CHANNEL0"/></diffuse>
          </lambert>
        </technique>
      </profile_COMMON>
    </effect>
    <effect id="fx_gray">
      <profile_COMMON>
        <technique sid="common">
          <lambert><diffuse><color>0.55 0.55 0.55 1</color></diffuse></lambert>
        </technique>
      </profile_COMMON>
    </effect>
  </library_effects>
  <library_materials>
    <material id="mat_tex" name="mat_tex"><instance_effect url="#fx_tex"/></material>
    <material id="mat_gray" name="mat_gray"><instance_effect url="#fx_gray"/></material>
  </library_materials>
  <library_geometries>
    <geometry id="box_geo" name="box">
      <mesh>
        <source id="box_pos">
          <float_array id="box_pos_arr" count="{len(all_pos) * 3}">{pos_txt}</float_array>
          <technique_common>
            <accessor source="#box_pos_arr" count="{len(all_pos)}" stride="3">
              <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <source id="box_uv">
          <float_array id="box_uv_arr" count="{len(uv_arr) * 2}">{uv_txt}</float_array>
          <technique_common>
            <accessor source="#box_uv_arr" count="{len(uv_arr)}" stride="2">
              <param name="S" type="float"/><param name="T" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <vertices id="box_vtx"><input semantic="POSITION" source="#box_pos"/></vertices>
        <triangles material="mat_tex_sym" count="2">
          <input semantic="VERTEX" source="#box_vtx" offset="0"/>
          <input semantic="TEXCOORD" source="#box_uv" offset="1" set="0"/>
          <p>{p_of(top_tris)}</p>
        </triangles>
        <triangles material="mat_gray_sym" count="10">
          <input semantic="VERTEX" source="#box_vtx" offset="0"/>
          <input semantic="TEXCOORD" source="#box_uv" offset="1" set="0"/>
          <p>{p_of(gray_tris)}</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="Scene" name="Scene">
      <node id="node" name="node">
        <instance_geometry url="#box_geo">
          <bind_material>
            <technique_common>
              <instance_material symbol="mat_tex_sym" target="#mat_tex">
                <bind_vertex_input semantic="CHANNEL0" input_semantic="TEXCOORD" input_set="0"/>
              </instance_material>
              <instance_material symbol="mat_gray_sym" target="#mat_gray"/>
            </technique_common>
          </bind_material>
        </instance_geometry>
      </node>
    </visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#Scene"/></scene>
</COLLADA>
"""
    with open(path, "w", encoding="utf-8") as f:
        f.write(dae)
    print("wrote", path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--flip-v", action="store_true", help="翻转顶面贴图上下方向")
    args = ap.parse_args()

    os.makedirs(MESH_DIR, exist_ok=True)
    make_charuco_png()
    make_marker_pngs()
    make_box_dae(os.path.join(MESH_DIR, "board.dae"), PLATE, PLATE, PLATE_TH,
                 "charuco_5x5.png", flip_v=args.flip_v)
    for mid in (1, 2, 3):
        make_box_dae(os.path.join(MESH_DIR, f"marker_cube_{mid}.dae"), CUBE, CUBE, CUBE,
                     f"marker_{mid}.png", flip_v=args.flip_v)
    print("\n完成。若之前已 colcon build，需重新 colcon build 让新资源进入 install/。")


if __name__ == "__main__":
    main()
