"""RGB-D scanning engine: frame-to-frame point-to-plane ICP tracking, TSDF
fusion, keyframe pose graph with loop closure for drift correction on longer
scans.

Not a byte-for-byte port of any particular vendor pipeline -- a practical
subset (ICP tracking + TSDF + lightweight pose-graph loop closure) built on
Open3D's own registration/integration modules. Frame-to-frame tracking uses
ICP over downsampled point clouds rather than Open3D's compute_rgbd_odometry:
profiling on this CPU showed the latter costs ~0.5s/frame even at half
resolution (it scales with pixel count through an image pyramid), while ICP
over a few thousand downsampled points is the same job at a cost that scales
with point count instead.

Every accepted frame's depth+color is kept on disk (not just in the live TSDF),
so that after pose-graph optimization the whole scan can be re-fused from
scratch on the corrected poses -- the live TSDF uses un-corrected poses and is
only an on-screen preview.
"""
import os
import sys
import queue
import threading
from dataclasses import dataclass, field

import numpy as np
import cv2
import open3d as o3d

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))  # modules/ferret/ for ferret_camera.py

from ferret_camera import Intrinsics


def intrinsics_to_o3d(intr: Intrinsics) -> o3d.camera.PinholeCameraIntrinsic:
    return o3d.camera.PinholeCameraIntrinsic(intr.width, intr.height, intr.fx, intr.fy, intr.cx, intr.cy)


def make_rgbd_image(depth_mm: np.ndarray, color_bgr: np.ndarray, depth_trunc_m=4.0):
    color_rgb = color_bgr[:, :, ::-1].copy()
    depth_o3d = o3d.geometry.Image(depth_mm)
    color_o3d = o3d.geometry.Image(np.ascontiguousarray(color_rgb))
    return o3d.geometry.RGBDImage.create_from_color_and_depth(
        color_o3d, depth_o3d, depth_scale=1000.0, depth_trunc=depth_trunc_m, convert_rgb_to_intensity=False
    )


@dataclass
class ScanStats:
    frames_captured: int = 0
    frames_accepted: int = 0
    frames_rejected: int = 0
    keyframes: int = 0
    loop_closures: int = 0
    tracking_losses: int = 0
    relocalizations: int = 0


class ScanEngine:
    """Feed it RGBD frames; it tracks pose, fuses into a TSDF volume for a
    live preview, keeps a pose graph of keyframes for loop-closure
    correction, and writes every accepted frame to disk so the whole scan
    can be re-fused on corrected poses once the pose graph is optimized.
    """

    def __init__(self, intr: Intrinsics, frames_dir: str,
                 live_voxel_resolution=160, final_voxel_resolution=512, sdf_trunc=0.02,
                 keyframe_every=15, odometry_depth_max=4.0,
                 volume_length=2.0, volume_origin=(-1.0, -1.0, -0.3)):
        self.intr = intr
        self.o3d_intr = intrinsics_to_o3d(intr)
        self.sdf_trunc = sdf_trunc
        self.odometry_depth_max = odometry_depth_max
        self.volume_length = volume_length
        self.volume_origin = np.asarray(volume_origin, dtype=np.float64)
        # UniformTSDFVolume.integrate() cost scales with the dense grid's
        # cell count: profiling measured ~69ms/frame at resolution=512
        # (134M cells) vs ~9ms/frame on the (broken, see below) hash-based
        # ScalableTSDFVolume. Since every frame is kept on disk regardless,
        # the live volume only needs to be good enough for on-screen
        # feedback during the scan -- it's rebuilt at final_voxel_resolution
        # from the saved frames in refuse_from_disk() when the scan finishes
        # (or the pose graph periodically re-optimizes). resolution=160 on
        # a 2m volume is 12.5mm voxels, ~4M cells, fast enough to integrate
        # every frame live.
        self.live_voxel_resolution = live_voxel_resolution
        self.final_voxel_resolution = final_voxel_resolution
        self.voxel_length = volume_length / live_voxel_resolution

        self.frames_dir = frames_dir
        os.makedirs(frames_dir, exist_ok=True)

        # Saving every accepted frame to disk (for refuse_from_disk) does
        # blocking file I/O; run it on a background thread so it never stalls
        # the capture/tracking loop. Frames are queued in capture order and
        # written in that same order, so frame_<N> on disk always matches
        # frame_records[i].
        self._save_queue = queue.Queue(maxsize=64)
        self._save_thread = threading.Thread(target=self._save_worker, daemon=True)
        self._save_thread.start()

        # ScalableTSDFVolume silently integrates nothing under this Open3D
        # build (verified against Open3D's own tutorial dataset: integrate()
        # runs without error but extract_point_cloud()/extract_triangle_mesh()
        # always come back empty). UniformTSDFVolume, the fixed-size/simple
        # dense-grid sibling, works correctly -- so a fixed scan volume is
        # used instead of the hash-grid one that would grow with the scan.
        self.volume = self._new_volume(self.live_voxel_resolution)

        self.keyframe_every = keyframe_every
        # Starts empty: the first keyframe becomes node 0 itself (see
        # _maybe_add_keyframe). A placeholder identity node here used to sit
        # at index 0 with no edges ever connecting to it -- global_optimization
        # warned "graph is not connected" because that node really wasn't.
        self.pose_graph = o3d.pipelines.registration.PoseGraph()

        self.current_pose = np.eye(4)  # world <- camera, accumulated live pose
        self._prev_tracking_cloud = None
        self._prev_pose = np.eye(4)
        self._keyframes = []  # list of (node_id, pose_at_capture, point_cloud_down)
        self.stats = ScanStats()
        self._frame_index = 0

        # Tracking-loss state: consecutive low-fitness ICP results. While
        # lost, frames are neither integrated nor saved -- only relocalization
        # attempts run -- until one matches the accumulated model well enough
        # to resume from, mirroring CrealityScan's "point the camera back"
        # behaviour rather than silently drifting the model.
        self._consecutive_tracking_failures = 0
        self.is_tracking_lost = False
        self.TRACKING_LOSS_THRESHOLD = 3  # consecutive failures before declaring loss
        self.RELOCALIZATION_FITNESS_MIN = 0.4  # stricter than normal tracking's 0.3: a false relocalization is worse than staying lost

        # Every accepted frame's live pose and the keyframe node id active
        # at the time, so refuse_from_disk() can correct it after
        # optimization: frame_records[i] = (frame_path_stub, live_pose, keyframe_node_id)
        self.frame_records = []

        # Periodic live pose-graph optimization + TSDF re-fusion: every
        # LIVE_OPTIMIZE_EVERY keyframes, the pose graph is re-solved and the
        # on-screen model is rebuilt on the corrected poses, rather than
        # only once at the very end of the scan.
        self.LIVE_OPTIMIZE_EVERY = 6
        self._keyframes_since_optimize = 0

    def _new_volume(self, resolution):
        return o3d.pipelines.integration.UniformTSDFVolume(
            length=self.volume_length,
            resolution=resolution,
            sdf_trunc=self.sdf_trunc,
            color_type=o3d.pipelines.integration.TSDFVolumeColorType.RGB8,
            origin=self.volume_origin,
        )

    def _integrate(self, rgbd, pose_world_from_cam):
        extrinsic = np.linalg.inv(pose_world_from_cam)
        self.volume.integrate(rgbd, self.o3d_intr, extrinsic)

    def _downsampled_cloud(self, rgbd, voxel=0.01):
        pcd = o3d.geometry.PointCloud.create_from_rgbd_image(rgbd, self.o3d_intr)
        if len(pcd.points) > 0:
            pcd = pcd.voxel_down_sample(voxel)
            # Point-to-plane ICP (used for loop closures) needs normals on
            # both clouds it's given; estimate them once here so every
            # keyframe cloud is ready to be either source or target.
            pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 2, max_nn=30))
        return pcd

    def _save_worker(self):
        while True:
            item = self._save_queue.get()
            if item is None:
                self._save_queue.task_done()
                return
            stub, depth_mm, color_bgr = item
            cv2.imwrite(stub + "_depth.png", depth_mm)  # 16-bit PNG, lossless
            cv2.imwrite(stub + "_color.jpg", color_bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
            self._save_queue.task_done()

    def _save_frame_to_disk(self, depth_mm, color_bgr, frame_index):
        """Queues the frame for background writing and returns its path stub
        immediately -- does not block on the actual disk I/O.
        """
        stub = os.path.join(self.frames_dir, f"frame_{frame_index:06d}")
        self._save_queue.put((stub, depth_mm, color_bgr))
        return stub

    def wait_for_pending_saves(self):
        """Blocks until every queued frame has actually been written to disk.
        Call this before refuse_from_disk()."""
        self._save_queue.join()

    def _tracking_cloud(self, rgbd_full, voxel=0.015):
        """Downsampled, normal-estimated point cloud used for frame-to-frame
        ICP tracking. Built from the full-resolution RGBD frame (not a
        resized copy) so intrinsics stay simple; voxel_down_sample does the
        actual cost reduction -- an ICP correspondence search over a few
        thousand points is what makes tracking fast, not the pixel count
        odometry started from.
        """
        pcd = o3d.geometry.PointCloud.create_from_rgbd_image(rgbd_full, self.o3d_intr)
        if len(pcd.points) == 0:
            return pcd
        pcd = pcd.voxel_down_sample(voxel)
        pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 2, max_nn=30))
        return pcd

    def _model_snapshot_cloud(self, voxel=0.015):
        """A downsampled, normal-estimated point cloud of the accumulated
        model, for relocalization to register a lost frame against -- not
        just the previous frame, the whole scan so far.
        """
        pcd = self.volume.extract_point_cloud()
        if len(pcd.points) == 0:
            return pcd
        pcd = pcd.voxel_down_sample(voxel)
        pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 2, max_nn=30))
        return pcd

    def _try_relocalize(self, tracking_cloud):
        """Attempts to register the current frame against the accumulated
        model, seeded from the last known-good pose plus a small spread of
        candidate poses around it (the camera may have moved a bit while
        lost, not stayed exactly still). Returns a world_from_cam pose on a
        confident match, else None.
        """
        model_cloud = self._model_snapshot_cloud()
        if len(model_cloud.points) < 100 or len(tracking_cloud.points) < 50:
            return None

        last_good_pose = self._prev_pose
        candidate_inits = [last_good_pose]
        # A handful of small rotational nudges around the last good pose:
        # cheap insurance against the camera having drifted slightly off
        # axis while lost, without a full global search.
        for axis, angle_deg in [((0, 1, 0), 15), ((0, 1, 0), -15), ((1, 0, 0), 15), ((1, 0, 0), -15)]:
            R = o3d.geometry.get_rotation_matrix_from_axis_angle(
                np.array(axis, dtype=np.float64) * np.deg2rad(angle_deg)
            )
            nudged = last_good_pose.copy()
            nudged[:3, :3] = last_good_pose[:3, :3] @ R
            candidate_inits.append(nudged)

        # tracking_cloud is in camera coordinates, model_cloud (extracted
        # from the TSDF volume) is in world coordinates -- the volume is
        # always integrated with extrinsic = inv(world_from_cam), so its
        # content lives in world space directly. ICP's init therefore wants
        # a camera->world transform, i.e. exactly a world_from_cam pose with
        # no extra inversion.
        best_result = None
        for init_world_from_cam in candidate_inits:
            result = o3d.pipelines.registration.registration_icp(
                tracking_cloud, model_cloud,
                max_correspondence_distance=self.voxel_length * 20,
                init=init_world_from_cam,
                estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPlane(),
                criteria=o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=50),
            )
            if best_result is None or result.fitness > best_result.fitness:
                best_result = result

        if best_result is None or best_result.fitness < self.RELOCALIZATION_FITNESS_MIN:
            return None

        # best_result.transformation maps tracking_cloud onto model_cloud,
        # both already expressed in world coordinates -- so it *is* the
        # recovered world_from_cam pose directly (no extra composition
        # against best_init the way frame-to-frame tracking composes
        # against _prev_pose).
        return best_result.transformation

    def process_frame(self, depth_mm: np.ndarray, color_bgr: np.ndarray) -> bool:
        """Returns True if the frame tracked and was fused, False if rejected
        or while tracking is lost (see is_tracking_lost)."""
        self.stats.frames_captured += 1
        self._frame_index += 1

        rgbd_full = make_rgbd_image(depth_mm, color_bgr, depth_trunc_m=self.odometry_depth_max)
        # Tracking runs on a voxel-downsampled point cloud via ICP rather
        # than Open3D's compute_rgbd_odometry: on this CPU the latter costs
        # ~0.5s/frame even at half resolution (profiled), because its cost
        # scales with pixel count through a multi-level image pyramid.
        # Point-to-plane ICP over a few thousand downsampled points is the
        # same tracking job at a cost that scales with point count instead.
        tracking_cloud = self._tracking_cloud(rgbd_full)

        if self._prev_tracking_cloud is None or len(tracking_cloud.points) < 50:
            # First frame (or a frame with no usable geometry): identity
            # pose, always accepted. The very first frame is forced to
            # become keyframe node 0, so the pose graph always starts with a
            # node and every later frame has a valid node_id to anchor to.
            is_first_frame = self._prev_tracking_cloud is None
            self._integrate(rgbd_full, self.current_pose)
            self._prev_tracking_cloud = tracking_cloud
            self._prev_pose = self.current_pose.copy()
            self.stats.frames_accepted += 1
            stub = self._save_frame_to_disk(depth_mm, color_bgr, self._frame_index)
            node_id = self._maybe_add_keyframe(rgbd_full, force=is_first_frame)
            self.frame_records.append((stub, self.current_pose.copy(), node_id))
            return True

        if self.is_tracking_lost:
            # Don't track frame-to-frame against the last (possibly garbage)
            # frame while lost -- only try to relocalize against the model
            # built from known-good frames. Nothing is integrated or saved
            # until that succeeds.
            recovered_pose = self._try_relocalize(tracking_cloud)
            if recovered_pose is None:
                self.stats.frames_rejected += 1
                return False

            self.is_tracking_lost = False
            self._consecutive_tracking_failures = 0
            self.stats.relocalizations += 1
            self._integrate(rgbd_full, recovered_pose)
            self.current_pose = recovered_pose
            self._prev_tracking_cloud = tracking_cloud
            self._prev_pose = recovered_pose
            self.stats.frames_accepted += 1
            stub = self._save_frame_to_disk(depth_mm, color_bgr, self._frame_index)
            node_id = self._maybe_add_keyframe(rgbd_full)
            self.frame_records.append((stub, recovered_pose.copy(), node_id))
            return True

        result = o3d.pipelines.registration.registration_icp(
            tracking_cloud, self._prev_tracking_cloud,
            max_correspondence_distance=self.voxel_length * 10,
            init=np.eye(4),
            estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            criteria=o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=30),
        )

        if result.fitness < 0.3:
            self.stats.frames_rejected += 1
            self._consecutive_tracking_failures += 1
            # Deliberately NOT updating _prev_tracking_cloud/_prev_pose here:
            # chaining the next frame against a frame that itself failed to
            # register is exactly how the drifted "ghost" duplicates
            # happened before this change. _prev_pose stays the last
            # confidently-tracked pose, which relocalization below seeds from.
            if self._consecutive_tracking_failures >= self.TRACKING_LOSS_THRESHOLD and not self.is_tracking_lost:
                self.is_tracking_lost = True
                self.stats.tracking_losses += 1
            return False

        self._consecutive_tracking_failures = 0

        # result.transformation maps tracking_cloud (current frame) onto
        # _prev_tracking_cloud (previous frame), i.e. prev_cam_from_cur_cam --
        # the same convention process_frame's pose chaining expects.
        new_pose = self._prev_pose @ result.transformation

        self._integrate(rgbd_full, new_pose)
        self.current_pose = new_pose
        self._prev_tracking_cloud = tracking_cloud
        self._prev_pose = new_pose
        self.stats.frames_accepted += 1
        stub = self._save_frame_to_disk(depth_mm, color_bgr, self._frame_index)
        node_id = self._maybe_add_keyframe(rgbd_full)
        self.frame_records.append((stub, new_pose.copy(), node_id))

        if self._keyframes_since_optimize >= self.LIVE_OPTIMIZE_EVERY:
            self._keyframes_since_optimize = 0
            self._live_reoptimize()

        return True

    def _live_reoptimize(self):
        """Re-solves the pose graph against chain + loop-closure edges
        accumulated so far, and re-fuses the live TSDF on the corrected
        poses -- applied periodically during the scan (not only once at the
        end), so drift correction is visible while scanning rather than only
        in the saved result.
        """
        if len(self.pose_graph.edges) == 0:
            return
        self.optimize_pose_graph()
        # Frames are written to disk on a background thread (see
        # _save_frame_to_disk); the most recently captured ones may not have
        # hit disk yet, and refuse_from_disk() reads every frame back with
        # cv2.imread -- wait for the queue to drain first so it doesn't read
        # a half-written file or skip one.
        self.wait_for_pending_saves()
        self.refuse_from_disk()

    def _maybe_add_keyframe(self, rgbd, force=False):
        """Returns the keyframe node_id that is 'active' for the current
        frame: the one just added, or the most recent existing one.

        `force` makes the very first processed frame always become a
        keyframe (node 0), regardless of keyframe_every -- otherwise the
        pose graph starts with no node at all until the first keyframe_every
        boundary, and every frame before that has no valid node_id to record
        in frame_records.
        """
        if not force and self._frame_index % self.keyframe_every != 0:
            return (len(self.pose_graph.nodes) - 1) if self._keyframes else None

        pose = self.current_pose.copy()
        pcd = self._downsampled_cloud(rgbd)
        if not force and len(pcd.points) < 50:
            return (len(self.pose_graph.nodes) - 1) if self._keyframes else None

        node_id = len(self.pose_graph.nodes)
        self.pose_graph.nodes.append(o3d.pipelines.registration.PoseGraphNode(pose))

        if self._keyframes:
            prev_node_id, prev_pose, _ = self._keyframes[-1]
            odo = np.linalg.inv(prev_pose) @ pose
            info = np.eye(6) * 10.0
            self.pose_graph.edges.append(
                o3d.pipelines.registration.PoseGraphEdge(
                    prev_node_id, node_id, odo, info, uncertain=False
                )
            )

        self._try_loop_closures(node_id, pose, pcd)
        self._keyframes.append((node_id, pose, pcd))
        self.stats.keyframes += 1
        self._keyframes_since_optimize += 1
        return node_id

    def _try_loop_closures(self, node_id, pose, pcd, max_candidates=5, dist_threshold=1.5):
        """Compare this keyframe against earlier, non-adjacent keyframes whose
        poses are already spatially close; register with ICP; add a strong
        edge on success. This is the loop-closure step that keeps a long scan
        (e.g. orbiting an object, or walking a wall) from drifting.
        """
        candidates = []
        for other_node_id, other_pose, other_pcd in self._keyframes[:-2]:  # skip immediate neighbour
            d = np.linalg.norm(pose[:3, 3] - other_pose[:3, 3])
            if d < dist_threshold:
                candidates.append((d, other_node_id, other_pose, other_pcd))
        candidates.sort(key=lambda c: c[0])

        for _, other_node_id, other_pose, other_pcd in candidates[:max_candidates]:
            init = np.linalg.inv(other_pose) @ pose
            result = o3d.pipelines.registration.registration_icp(
                pcd, other_pcd, max_correspondence_distance=self.voxel_length * 6,
                init=init,
                estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            )
            if result.fitness < 0.3:
                continue
            info = o3d.pipelines.registration.get_information_matrix_from_point_clouds(
                pcd, other_pcd, self.voxel_length * 6, result.transformation
            )
            self.pose_graph.edges.append(
                o3d.pipelines.registration.PoseGraphEdge(
                    node_id, other_node_id, result.transformation, info, uncertain=True
                )
            )
            self.stats.loop_closures += 1

    def optimize_pose_graph(self):
        """Globally optimizes keyframe poses using chain + loop-closure edges.
        Returns True if optimization ran (i.e. there were edges to use).
        """
        if len(self.pose_graph.edges) == 0:
            return False
        option = o3d.pipelines.registration.GlobalOptimizationOption(
            max_correspondence_distance=self.voxel_length * 6,
            edge_prune_threshold=0.25,
            reference_node=0,
        )
        o3d.pipelines.registration.global_optimization(
            self.pose_graph,
            o3d.pipelines.registration.GlobalOptimizationLevenbergMarquardt(),
            o3d.pipelines.registration.GlobalOptimizationConvergenceCriteria(),
            option,
        )
        return True

    def extract_mesh(self):
        return self.volume.extract_triangle_mesh()

    def extract_point_cloud(self):
        return self.volume.extract_point_cloud()

    def refuse_from_disk(self, progress_cb=None, resolution=None):
        """Rebuilds the TSDF volume from scratch, reading every saved frame
        back from disk and fusing it at a pose corrected by its nearest
        keyframe's optimization delta (optimized_pose @ inv(live_pose_at_keyframe) @ live_pose_at_frame).
        Call after optimize_pose_graph(). Returns the new volume.

        `resolution` defaults to live_voxel_resolution (fast, used by the
        periodic live re-fuse during scanning); pass final_voxel_resolution
        explicitly for the one high-detail rebuild when the scan is saved.
        """
        resolution = resolution if resolution is not None else self.live_voxel_resolution
        fresh_volume = self._new_volume(resolution)

        # live pose recorded at each keyframe node, to compute each frame's
        # correction relative to its nearest keyframe. Node 0 is always the
        # first processed frame (forced to be a keyframe), so it's in here too.
        keyframe_live_pose = {node_id: pose for node_id, pose, _ in self._keyframes}

        n = len(self.frame_records)
        for idx, (stub, live_pose, node_id) in enumerate(self.frame_records):
            optimized_pose = self.pose_graph.nodes[node_id].pose
            live_pose_at_keyframe = keyframe_live_pose.get(node_id, np.eye(4))
            correction = optimized_pose @ np.linalg.inv(live_pose_at_keyframe)
            corrected_pose = correction @ live_pose

            depth_mm = cv2.imread(stub + "_depth.png", cv2.IMREAD_UNCHANGED)
            color_bgr = cv2.imread(stub + "_color.jpg", cv2.IMREAD_COLOR)
            rgbd = make_rgbd_image(depth_mm, color_bgr, depth_trunc_m=self.odometry_depth_max)
            extrinsic = np.linalg.inv(corrected_pose)
            fresh_volume.integrate(rgbd, self.o3d_intr, extrinsic)

            if progress_cb is not None and idx % 10 == 0:
                progress_cb(idx, n)

        self.volume = fresh_volume
        return fresh_volume
