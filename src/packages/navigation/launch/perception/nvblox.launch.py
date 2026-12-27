# SPDX-FileCopyrightText: NVIDIA CORPORATION & AFFILIATES
# Copyright (c) 2024 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# SPDX-License-Identifier: Apache-2.0

from typing import List, Tuple

from launch import Action, LaunchDescription
from launch_ros.descriptions import ComposableNode
import isaac_ros_launch_utils as lu

from nvblox_ros_python_utils.nvblox_launch_utils import NvbloxMode, NvbloxCamera
from nvblox_ros_python_utils.nvblox_constants import NVBLOX_CONTAINER_NAME


def get_isaac_sim_remappings(mode: NvbloxMode, num_cameras: int,
                             lidar: bool) -> List[Tuple[str, str]]:
    remappings = []
    camera_names = ['front_stereo_camera', 'left_stereo_camera',
                    'right_stereo_camera'][:num_cameras]
    for i, name in enumerate(camera_names):
        remappings.append((f'camera_{i}/depth/image', f'{name}/depth/ground_truth'))
        remappings.append((f'camera_{i}/depth/camera_info', f'{name}/left/camera_info'))
        remappings.append((f'camera_{i}/color/image', f'{name}/left/image_raw'))
        remappings.append((f'camera_{i}/color/camera_info', f'{name}/left/camera_info'))
    if mode is NvbloxMode.people_segmentation:
        remappings.append(
            ('camera_0/mask/image', '/semantic_conversion/front_stereo_camera/semantic_mono8'))
        remappings.append(('camera_0/mask/camera_info', '/front_stereo_camera/left/camera_info'))
    if lidar:
        remappings.append(('pointcloud', '/front_3d_lidar/point_cloud'))
    return remappings


def get_realsense_remappings(mode: NvbloxMode, num_cameras: int = 1) -> List[Tuple[str, str]]:
    # NOTE(xinjieyao, 04.09.2024): Current in this function we only support:
    # - On/off emitter flashing + realsense_splitter on camera_0 (front camera).
    # - (Optional) people segmentation on all cameras.
    # - (Optional) people detection on all cameras.

    remappings = []
    for i in range(0, num_cameras):
        if i == 0:
            # Only cam0 (i == 0) runs splitter.
            remappings.append(
                (f'camera_{i}/depth/image', f'/camera{i}/realsense_splitter_node/output/depth'))
            remappings.append((f'camera_{i}/depth/camera_info', f'/camera{i}/depth/camera_info'))
        else:
            remappings.append((f'camera_{i}/depth/image', f'/camera{i}/depth/image_rect_raw'))
            remappings.append((f'camera_{i}/depth/camera_info', f'/camera{i}/depth/camera_info'))

        if mode is NvbloxMode.people_segmentation:
            # nvblox takes resized images from semseg inputs
            remappings.append(
                (f'camera_{i}/color/image', f'/camera{i}/segmentation/image_resized'))
            remappings.append(
                (f'camera_{i}/color/camera_info', f'/camera{i}/segmentation/camera_info_resized'))
            remappings.append((f'camera_{i}/mask/image', f'/camera{i}/segmentation/people_mask'))
            remappings.append(
                (f'camera_{i}/mask/camera_info', f'/camera{i}/segmentation/camera_info_resized'))

        else:
            remappings.append((f'camera_{i}/color/image', f'/camera{i}/color/image_raw'))
            remappings.append((f'camera_{i}/color/camera_info', f'/camera{i}/color/camera_info'))

            if mode is NvbloxMode.people_detection:
                remappings.append((f'camera_{i}/mask/image', f'/camera{i}/detection/people_mask'))
                remappings.append(
                    (f'camera_{i}/mask/camera_info', f'/camera{i}/color/camera_info'))

    return remappings


def get_zed_remappings(mode: NvbloxMode) -> List[Tuple[str, str]]:
    assert mode is NvbloxMode.static, 'Nvblox only supports static mode for ZED cameras.'
    remappings = []
    remappings.append(('camera_0/depth/image', '/zed/zed_node/depth/depth_registered'))
    remappings.append(('camera_0/depth/camera_info', '/zed/zed_node/depth/camera_info'))
    remappings.append(('camera_0/color/image', '/zed/zed_node/rgb/image_rect_color'))
    remappings.append(('camera_0/color/camera_info', '/zed/zed_node/rgb/camera_info'))
    remappings.append(('pose', '/zed/zed_node/pose'))
    return remappings


def add_nvblox(args: lu.ArgumentContainer) -> List[Action]:

    mode = NvbloxMode[args.mode]
    camera = NvbloxCamera[args.camera]
    num_cameras = int(args.num_cameras)
    use_lidar = lu.is_true(args.lidar)

    if camera == NvbloxCamera.realsense:
        assert args.num_cameras == 1, 'NvbloxCamera.realsense shall only be set for num_cameras==1'

    base_config = lu.get_path('navigation', 'config/nvblox/nvblox_base.yaml')
    realsense_config = lu.get_path('navigation',
                                   'config/nvblox/specializations/nvblox_realsense.yaml')

    mode_config = {}

    remappings = get_realsense_remappings(mode, num_cameras)
    camera_config = realsense_config

    parameters = []
    parameters.append(base_config)
    parameters.append(mode_config)
    parameters.append(camera_config)
    parameters.append({'num_cameras': num_cameras})
    parameters.append({'use_lidar': use_lidar})
    parameters.append({'global_frame': args.global_frame})

    # Add the nvblox node.
    nvblox_node = ComposableNode(
        name='nvblox_node',
        package='nvblox_ros',
        plugin='nvblox::NvbloxNode',
        remappings=remappings,
        parameters=parameters,
    )

    # Small depth images for low_obstacle_layer in the costmaps
    depth_reducer = ComposableNode(
        name='depth_reducer',
        package='low_obstacle_layer',
        plugin='low_obstacle_layer::DepthReducer',
        remappings=[('depth', '/camera0/realsense_splitter_node/output/depth')],
        parameters=[{'factor': 4, 'rate': 10.0}],
    )

    actions = []
    if args.run_standalone:
        actions.append(lu.component_container(args.container_name))
    actions.append(lu.load_composable_nodes(args.container_name, [nvblox_node, depth_reducer]))
    actions.append(
        lu.log_info(
            ["Starting nvblox with the '",
             str(camera), "' camera in '",
             str(mode), "' mode."]))
    return actions


def generate_launch_description() -> LaunchDescription:
    args = lu.ArgumentContainer()
    args.add_arg('mode')
    args.add_arg('camera')
    args.add_arg('num_cameras', 1)
    args.add_arg('lidar', 'False')
    args.add_arg('global_frame', 'odom')
    args.add_arg('container_name', NVBLOX_CONTAINER_NAME)
    args.add_arg('run_standalone', 'False')

    args.add_opaque_function(add_nvblox)
    return LaunchDescription(args.get_launch_actions())
