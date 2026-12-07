#!/usr/bin/env python3

"""
Copyright 2024 Panasonic Advanced Technology Development Co.,Ltd. (Liu Yang)
Distributed under MIT license. See LICENSE for more information.
"""

import numpy as np
import argparse
import q3dviewer as q3d
from q3dviewer.Qt.QtWidgets import QLabel, QDoubleSpinBox, QVBoxLayout, QPushButton, QFileDialog, QGroupBox
from q3dviewer.Qt import QtCore
from q3dviewer.utils.maths import matrix_to_quaternion, euler_to_matrix, matrix_to_euler
from q3dviewer.utils.cloud_io import load_pcd, save_pcd
from q3dviewer.utils.cloud_registration import matching

try:
    import open3d as o3d
except ImportError:
    print(
        "\033[91mWarning: open3d is not installed. Please install it to use this tool.\033[0m")
    print("\033[93mYou can install it using: pip install open3d\033[0m")
    exit(1)


def load_pcd_with_max(name, max_points=None):
    """Load a point cloud, optionally limiting the number of points."""
    cloud = load_pcd(name)
    if max_points is not None and cloud.size > max_points:
        print(
            f"{name} has more than {max_points} points, randomly sampling...")
        return cloud[np.random.choice(
            len(cloud), size=max_points, replace=False)]
    return cloud


class CustomDoubleSpinBox(QDoubleSpinBox):
    def __init__(self, decimals=4, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.decimals = decimals
        self.setDecimals(self.decimals)

    def textFromValue(self, value):
        return f"{value:.{self.decimals}f}"

    def valueFromText(self, text):
        # Remove prefix and suffix to extract the numeric value
        text = text.replace(self.prefix(), '').replace(
            self.suffix(), '').strip()
        return float(text)


class GICPMatchingViewer(q3d.Viewer):
    def __init__(self, source_cloud, target_cloud, source_name, target_name,
                 voxel_size=0.05, **kwargs):
        self.source_cloud = source_cloud  # Downsampled for display and ICP
        self.target_cloud = target_cloud  # For display and ICP
        self.source_name = source_name
        self.target_name = target_name
        self.voxel_size = voxel_size
        self.normal_radius = 0.1  # Radius for normal estimation
        self.icp_distance = 0.5  # Max correspondence distance for ICP
        self.t_init = np.array([0, 0, 0])
        self.R_init = np.eye(3)
        super().__init__(**kwargs)

    def default_gl_setting(self, glwidget):
        glwidget.set_bg_color('#ffffff')
        glwidget.set_cam_position(distance=10)

    def add_control_panel(self, main_layout):
        setting_layout = QVBoxLayout()
        setting_layout.setAlignment(QtCore.Qt.AlignTop)

        # XYZ translation
        label_xyz = QLabel("Set XYZ Translation:")
        setting_layout.addWidget(label_xyz)
        self.box_x = CustomDoubleSpinBox()
        self.box_x.setSingleStep(0.01)
        self.box_x.setRange(-100.0, 100.0)
        setting_layout.addWidget(self.box_x)
        self.box_y = CustomDoubleSpinBox()
        self.box_y.setSingleStep(0.01)
        self.box_y.setRange(-100.0, 100.0)
        setting_layout.addWidget(self.box_y)
        self.box_z = CustomDoubleSpinBox()
        self.box_z.setSingleStep(0.01)
        self.box_z.setRange(-100.0, 100.0)
        setting_layout.addWidget(self.box_z)

        # Roll-Pitch-Yaw rotation
        label_rpy = QLabel("Set Roll-Pitch-Yaw:")
        setting_layout.addWidget(label_rpy)
        self.box_roll = CustomDoubleSpinBox()
        self.box_roll.setSingleStep(0.01)
        self.box_roll.setRange(-np.pi, np.pi)
        setting_layout.addWidget(self.box_roll)
        self.box_pitch = CustomDoubleSpinBox()
        self.box_pitch.setSingleStep(0.01)
        self.box_pitch.setRange(-np.pi, np.pi)
        setting_layout.addWidget(self.box_pitch)
        self.box_yaw = CustomDoubleSpinBox()
        self.box_yaw.setSingleStep(0.01)
        self.box_yaw.setRange(-np.pi, np.pi)
        setting_layout.addWidget(self.box_yaw)

        # ICP configuration group
        icp_group = QGroupBox("ICP Configuration")
        icp_layout = QVBoxLayout()

        # Voxel size control
        self.box_voxel_size = CustomDoubleSpinBox(decimals=2)
        self.box_voxel_size.setPrefix("Voxel Size: ")
        self.box_voxel_size.setSingleStep(0.01)
        self.box_voxel_size.setRange(0.01, 1.0)
        self.box_voxel_size.setValue(self.voxel_size)
        self.box_voxel_size.valueChanged.connect(self.update_voxel_size)
        icp_layout.addWidget(self.box_voxel_size)

        # Normal radius control
        self.box_normal_radius = CustomDoubleSpinBox(decimals=2)
        self.box_normal_radius.setPrefix("Normal Radius: ")
        self.box_normal_radius.setSingleStep(0.01)
        self.box_normal_radius.setRange(0.01, 1.0)
        self.box_normal_radius.setValue(self.normal_radius)
        self.box_normal_radius.valueChanged.connect(self.update_normal_radius)
        icp_layout.addWidget(self.box_normal_radius)

        # ICP distance control
        self.box_icp_distance = CustomDoubleSpinBox(decimals=2)
        self.box_icp_distance.setPrefix("ICP Distance: ")
        self.box_icp_distance.setSingleStep(0.1)
        self.box_icp_distance.setRange(0.1, 100.0)
        self.box_icp_distance.setValue(self.icp_distance)
        self.box_icp_distance.valueChanged.connect(self.update_icp_distance)
        icp_layout.addWidget(self.box_icp_distance)

        icp_group.setLayout(icp_layout)
        setting_layout.addWidget(icp_group)

        # ICP matching button
        self.gicp_button = QPushButton("Run ICP Matching")
        self.gicp_button.clicked.connect(self.perform_matching)
        setting_layout.addWidget(self.gicp_button)

        # Save button
        self.save_button = QPushButton("Save Aligned Source Cloud")
        self.save_button.clicked.connect(self.save_aligned)
        setting_layout.addWidget(self.save_button)

        self.save_merged_button = QPushButton("Save Merged Cloud")
        self.save_merged_button.clicked.connect(self.save_merged)
        setting_layout.addWidget(self.save_merged_button)

        # Connect value changes
        self.box_x.valueChanged.connect(self.apply_transform)
        self.box_y.valueChanged.connect(self.apply_transform)
        self.box_z.valueChanged.connect(self.apply_transform)
        self.box_roll.valueChanged.connect(self.apply_transform)
        self.box_pitch.valueChanged.connect(self.apply_transform)
        self.box_yaw.valueChanged.connect(self.apply_transform)

        main_layout.addLayout(setting_layout)

    def update_voxel_size(self):
        self.voxel_size = self.box_voxel_size.value()

    def update_normal_radius(self):
        self.normal_radius = self.box_normal_radius.value()

    def update_icp_distance(self):
        self.icp_distance = self.box_icp_distance.value()

    def apply_transform(self):
        """Update transformation parameters and apply to source using set_transform."""
        self.t_init = np.array([
            self.box_x.value(),
            self.box_y.value(),
            self.box_z.value()
        ])
        rpy = np.array([
            self.box_roll.value(),
            self.box_pitch.value(),
            self.box_yaw.value()
        ])
        self.R_init = euler_to_matrix(rpy)

        # Apply transformation to source
        T = np.eye(4, dtype=np.float32)
        T[:3, :3] = self.R_init
        T[:3, 3] = self.t_init
        self['source'].set_transform(T)

    def perform_matching(self):

        # Initial transformation
        T_init = np.eye(4)
        T_init[:3, :3] = self.R_init
        T_init[:3, 3] = self.t_init

        # Perform ICP registration using cloud_registration.matching
        T_result, result = matching(
            self.target_cloud, self.source_cloud,
            down_sampling_size=self.voxel_size,
            normal_radius=self.normal_radius,
            icp_distance=self.icp_distance,
            T_init=T_init,
            icp_model="gicp"
        )

        # Update transformation from result
        self.R_init = T_result[:3, :3]
        self.t_init = T_result[:3, 3]

        # Update UI (block signals to prevent multiple intermediate updates)
        rpy = matrix_to_euler(self.R_init)
        self.box_roll.blockSignals(True)
        self.box_pitch.blockSignals(True)
        self.box_yaw.blockSignals(True)
        self.box_x.blockSignals(True)
        self.box_y.blockSignals(True)
        self.box_z.blockSignals(True)

        self.box_roll.setValue(rpy[0])
        self.box_pitch.setValue(rpy[1])
        self.box_yaw.setValue(rpy[2])
        self.box_x.setValue(self.t_init[0])
        self.box_y.setValue(self.t_init[1])
        self.box_z.setValue(self.t_init[2])

        self.box_roll.blockSignals(False)
        self.box_pitch.blockSignals(False)
        self.box_yaw.blockSignals(False)
        self.box_x.blockSignals(False)
        self.box_y.blockSignals(False)
        self.box_z.blockSignals(False)

        print("\nICP Registration Result:")
        print(f"Fitness: {result.fitness:.6f}")

        # Update visualization once with final result
        self.apply_transform()

    def _aligned_source(self, source_cloud):
        # Create transformation matrix
        T = np.eye(4)
        T[:3, :3] = self.R_init
        T[:3, 3] = self.t_init

        # Transform point cloud
        source_transformed = source_cloud.copy()
        xyz = source_transformed['xyz']
        xyz_homogeneous = np.column_stack([xyz, np.ones(len(xyz))])
        xyz_transformed = (T @ xyz_homogeneous.T).T[:, :3]
        source_transformed['xyz'] = xyz_transformed
        return source_transformed

    def save_aligned(self):
        """Save the aligned source cloud to a PCD file using full resolution data."""
        # Open file dialog to select save location
        filename, _ = QFileDialog.getSaveFileName(
            self,
            "Save Aligned Source Point Cloud",
            "aligned_source.pcd",
            "PCD Files (*.pcd);;All Files (*)"
        )

        if filename:
            source_transformed = self._aligned_source(load_pcd(self.source_name))
            save_pcd(source_transformed, filename)
            print(f"Saved aligned source cloud to: {filename}")
            print(f"Full resolution points saved: {len(source_transformed)}")
        else:
            print("Save cancelled")

    def save_merged(self):
        """Save the target cloud and aligned source cloud as one PCD file."""
        filename, _ = QFileDialog.getSaveFileName(
            self,
            "Save Merged Point Cloud",
            "merged_cloud.pcd",
            "PCD Files (*.pcd);;All Files (*)"
        )

        if filename:
            target_cloud = load_pcd(self.target_name)
            source_cloud = self._aligned_source(load_pcd(self.source_name))
            merged_cloud = np.concatenate((target_cloud, source_cloud))
            save_pcd(merged_cloud, filename)
            print(f"Saved merged cloud to: {filename}")
            print(f"Points saved: {len(merged_cloud)}")
        else:
            print("Save cancelled")


def numpy_to_o3d(cloud_np):
    """Convert numpy structured array to Open3D point cloud."""
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(cloud_np['xyz'])
    return pcd


def main():
    parser = argparse.ArgumentParser(
        description="Find a T let T * source = target using ICP registration with interactive adjustment")
    parser.add_argument("source", type=str, help="Path to source PCD file")
    parser.add_argument("target", type=str, help="Path to target PCD file")
    parser.add_argument("--voxel_size", type=float, default=0.05,
                        help="Voxel size for downsampling (default: 0.05)")
    parser.add_argument("--max_points", type=int, default=10000000,
                        help="Maximum points to visualize (default: 10000000)")
    args = parser.parse_args()

    # Load point clouds
    print(f"Loading source: {args.source}")
    source_np = load_pcd_with_max(args.source, args.max_points)
    print(f"Source points: {len(source_np)}")

    print(f"Loading target: {args.target}")
    target_np = load_pcd_with_max(args.target, args.max_points)
    print(f"Target points: {len(target_np)}")

    # Create interactive viewer
    app = q3d.QApplication(["Matching Cloud"])
    viewer = GICPMatchingViewer(
        source_np,
        target_np,
        source_name=args.source,
        target_name=args.target,
        voxel_size=args.voxel_size,
        name='Matching Cloud')

    # Add visualization items
    grid_item = q3d.GridItem(size=100, spacing=10, color='#00000040')
    source_item = q3d.CloudItem(
        size=1, alpha=1, color_mode='FLAT', color="#ff4466")
    target_item = q3d.CloudItem(
        size=1, alpha=1, color_mode='FLAT', color="#00dd88")

    viewer.add_items({
        'grid': grid_item,
        'source': source_item,
        'target': target_item
    })

    # Set initial data
    viewer['source'].set_data(source_np)
    viewer['target'].set_data(target_np)
    viewer.apply_transform()

    viewer.show()
    app.exec()


if __name__ == "__main__":
    main()