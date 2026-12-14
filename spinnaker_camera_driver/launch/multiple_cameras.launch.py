# -----------------------------------------------------------------------------
# Copyright 2022 Bernd Pfrommer <bernd.pfrommer@gmail.com>
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
#

#
# Two Blackfly S USB3 cameras, synchronized by a *software trigger*:
# a thread in the driver sends TriggerSoftware to both cameras back to back
# at 'frame_rate'. Both images of a pair get the identical header stamp
# (host time of the trigger + 'time_offset'), on the same clock as the IMU.
#
# Topics: /<driver_name>/<cam_name>/image_raw, e.g. /stereo/blackfly_left/image_raw
#
# Live tuning (rqt_reconfigure on /<driver_name>, or ros2 param set), per camera, e.g.
#   ros2 param set /stereo blackfly_left.exposure_time 5000.0
# or flir_camera_msgs/CameraControl on /<driver_name>/<cam_name>/control (exposure [us], gain [dB]).
# Ranges come from config/<cam_type>.yaml; values the camera refuses are rejected.
# Changing the exposure moves the mid-exposure time: re-check time_offset.
#

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument as LaunchArg
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration as LaunchConfig
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare

camera_params = {
    'debug': False,
    'quiet': True,
    'compute_brightness': True,
    'dump_node_map': False,
    # 2x2 binning: 1616x1240 -> 808x620 (full field of view, 4x less data)
    'binning_x': 2,
    'binning_y': 2,
    'image_width': 808,
    'image_height': 620,
    'offset_x': 0,
    'offset_y': 0,
    # floats (not ints) for float nodes: rqt_reconfigure then shows a float slider
    'gain_auto': 'Off',
    'gain': 0.0,
    # keep exposure fixed: then the camera/IMU time offset is constant
    # and can be calibrated (e.g. Kalibr / Basalt timeshift_cam_imu)
    'exposure_auto': 'Off',
    'exposure_time': 9000.0,
    # limits used when exposure_auto is set to 'Continuous' at runtime (upper: see make_parameters)
    'auto_exposure_time_lower_limit': 100.0,
    # /<driver_name>/<cam_name>/control topic (flir_camera_msgs/CameraControl)
    'enable_external_control': True,
    'line2_selector': 'Line2',
    'line2_v33enable': False,
    'line3_selector': 'Line3',
    'line3_linemode': 'Input',
    # software trigger: frame rate is set by the trigger thread, not the camera
    'frame_rate_enable': False,
    'trigger_selector': 'FrameStart',
    'trigger_mode': 'On',
    'trigger_source': 'Software',
    'trigger_overlap': 'ReadOut',
    # chunk time stamp is required to associate frames with triggers
    'chunk_mode_active': True,
    'chunk_selector_frame_id': 'FrameID',
    'chunk_enable_frame_id': True,
    'chunk_selector_exposure_time': 'ExposureTime',
    'chunk_enable_exposure_time': True,
    'chunk_selector_gain': 'Gain',
    'chunk_enable_gain': True,
    'chunk_selector_timestamp': 'Timestamp',
    'chunk_enable_timestamp': True,
}


def make_parameters(context):
    cams = []
    for i in ('0', '1'):
        name = LaunchConfig(f'cam_{i}_name').perform(context)
        cam_type = LaunchConfig(f'cam_{i}_type').perform(context)
        serial = LaunchConfig(f'cam_{i}_serial').perform(context).strip('\'"')
        cams.append((name, cam_type, serial))

    frame_rate = float(LaunchConfig('frame_rate').perform(context))
    # auto exposure must leave time between triggers: 80 % of the period, within the config range
    auto_exposure_upper = min(0.8e6 / frame_rate, 30000.0) if frame_rate > 0 else 15000.0
    params = {
        'cameras': [c[0] for c in cams],
        'software_trigger_rate': frame_rate,
        'software_trigger_time_offset': float(LaunchConfig('time_offset').perform(context)),
    }
    for name, cam_type, serial in cams:
        parameter_file = PathJoinSubstitution(
            [FindPackageShare('spinnaker_camera_driver'), 'config', cam_type + '.yaml']
        ).perform(context)
        params.update({name + '.' + k: v for k, v in camera_params.items()})
        params[name + '.auto_exposure_time_upper_limit'] = auto_exposure_upper
        params[name + '.parameter_file'] = parameter_file
        params[name + '.serial_number'] = serial
        params[name + '.frame_id'] = name
    return params


def launch_setup(context, *args, **kwargs):
    """Create synchronized stereo camera driver."""
    container = ComposableNodeContainer(
        name='stereo_camera_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='spinnaker_synchronized_camera_driver',
                plugin='spinnaker_synchronized_camera_driver::SynchronizedCameraDriver',
                name=LaunchConfig('driver_name'),
                parameters=[make_parameters(context)],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ],
        output='screen',
    )  # end of container
    return [container]


def generate_launch_description():
    """Create composable node by calling opaque function."""
    return LaunchDescription(
        [
            LaunchArg('driver_name', default_value='stereo', description='driver node name'),
            LaunchArg('cam_0_name', default_value='blackfly_left', description='name of camera 0'),
            LaunchArg('cam_1_name', default_value='blackfly_right', description='name of camera 1'),
            LaunchArg('cam_0_type', default_value='blackfly_s', description='type of camera 0'),
            LaunchArg('cam_1_type', default_value='blackfly_s', description='type of camera 1'),
            LaunchArg(
                'cam_0_serial',
                default_value="'20190730'",
                description='FLIR serial number of camera 0 (in quotes!!)',
            ),
            LaunchArg(
                'cam_1_serial',
                default_value="'20190726'",
                description='FLIR serial number of camera 1 (in quotes!!)',
            ),
            LaunchArg(
                'frame_rate',
                default_value='60.0',
                description='software trigger rate [Hz], use an integer divisor of the IMU rate',
            ),
            LaunchArg(
                'time_offset',
                default_value='0.0',
                description='[s] added to trigger time for the image stamp (calibrated cam-IMU '
                'offset, e.g. trigger latency + exposure_time / 2)',
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
