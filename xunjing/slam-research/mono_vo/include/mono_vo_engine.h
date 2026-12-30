// mono_vo_engine.h -- public API of the self-developed pure monocular,
// IMU-free, feature-reprojection visual odometry engine (task-15).
//
//   xunjing/slam-research/mono_vo
//
// DESIGN CONTRACT (read before integrating)
// ------------------------------------------
//  * Pure monocular, PURE C++17 + OpenCV (core, imgproc, calib3d, video).
//    NO IMU, NO sensor, NO file I/O, NO CLI, NO threads, NO POSIX, NO Eigen,
//    NO global mutable state.  The engine never reads GT or any file.
//  * Single-threaded, synchronous, re-entrant use: construct ONE engine per
//    camera thread and call process() sequentially.  Not thread-safe for
//    concurrent calls on the same instance.  Multiple instances may live in
//    different threads (no shared state except immutable constants).
//  * Camera input frames are raw undistorted-or-distorted grayscale images of
//    the configured width x height.  If dist_coeffs is non-empty the engine
//    internally undistorts every frame (identity orientation, same K) and does
//    all geometry in the undistorted pinhole frame; features2d are reported in
//    BOTH raw input pixel coordinates (features2d) and undistorted/rectified
//    pinhole coordinates (features2d_undistorted).  If dist_coeffs is empty
//    the two are identical.
//  * World frame / scale convention: world = the camera frame of the first
//    successfully initialized reference view (T_wc = I there).  MONOCULAR
//    SCALE IS ARBITRARY: initialization fixes the camera-centre distance
//    between the two initialization views to 1.0 world unit (recoverPose
//    returns a unit translation), and all map points / poses live in that
//    scale.  Poses are NOT metric.  After an automatic reset a new world
//    frame and a new arbitrary unit are started (the trajectory has a
//    discontinuity by design; see reset_this_frame and resets_total).
//  * Poses are T_wc (camera -> world), row-major:
//        p_world = R_wc * p_cam + t_wc
//    (R_wc is the camera-to-world rotation; t_wc is the camera position in
//    world).  T_cw can be obtained by transposing R_wc and using
//    t_cw = -R_wc^T * t_wc.  Only trust R_wc/t_wc when pose_valid == true.
//  * Statuses:
//        Initializing : collecting a two-view initialization segment; no pose.
//        Tracking     : pose_valid == true; PnP on the 3D map succeeded.
//        Lost         : tracking failed this frame; pose_valid == false (the
//                       last valid pose is still returned for convenience);
//                       the engine retries with the surviving tracks and
//                       automatically resets after max_lost_frames failures.
//        Reset        : emitted ONCE on the frame where automatic reset was
//                       triggered (map cleared, initialization restarted);
//                       pose_valid == false.  Following frames are
//                       Initializing until two-view init succeeds again.
//        Error        : invalid input (empty/wrong size/wrong type image, or
//                       an internal OpenCV failure); message explains; the
//                       engine remains usable (next valid frame is processed).
//  * Initialization needs sufficient parallax: the engine tracks features
//    sequentially from the initialization reference frame and runs
//    findEssentialMat + recoverPose + triangulatePoints once the median
//    feature displacement reaches init_min_median_disparity_px; it requires
//    init_min_points good triangulated points and median triangulation angle
//    >= init_min_tri_angle_deg.  If it cannot initialize within
//    init_max_frames it restarts the reference frame (init_restarts_total).
//    On Isaac P0 (0.5 s stationary then slow forward motion) this typically
//    takes a few tens of frames; on EuRoC MH01 it initializes within the
//    first frames of motion.
//  * The engine uses anchor-based triangulation for map growth: a 2D track
//    without a landmark stores its anchor observation + anchor pose; once
//    the current frame is far enough away (>= tri_min_anchor_gap_frames) and
//    the triangulation angle >= tri_min_angle_deg with positive depths and
//    small reprojection, it becomes a 3D landmark.  No bundle adjustment /
//    loop closure.
//
// SOURCE FILES TO COPY INTO ANDROID (only these two are needed):
//    mono_vo/include/mono_vo_engine.h
//    mono_vo/src/mono_vo_engine.cpp
// Dependencies: OpenCV core, imgproc, calib3d, video.  No imgcodecs needed by
// the engine (only the host CLI uses imgcodecs to read images).
//
// Author: iekf-visual (task-15), 2026-12-28.  See README.md / docs/ANDROID_API.md.

#pragma once

#include <opencv2/core.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace xunjing {
namespace mono_vo {

/// Public API version.  Keep this in sync with monoVoVersion().
inline constexpr int kMonoVoApiVersionMajor = 2;
inline constexpr int kMonoVoApiVersionMinor = 2;
inline constexpr int kMonoVoApiVersionPatch = 0;

/// e.g. "xunjing_mono_vo 2.2.0 (pure monocular, no IMU, OpenCV-only; BA + reloc + map persistence + loop DB)"
const char* monoVoVersion();

/// Human readable state name: "INITIALIZING" / "TRACKING" / "LOST" /
/// "RESET" / "ERROR".
const char* monoVoStateName(int state);

enum class MonoVoState : int {
  Initializing = 0,  ///< two-view initialization in progress; pose_valid=false
  Tracking = 1,      ///< TRACKING; pose_valid=true
  Lost = 2,          ///< tracking failed this frame; pose_valid=false
  Reset = 3,         ///< one frame: automatic reset triggered; pose_valid=false
  Error = 4,         ///< invalid input / internal error; see message
};

/// Camera intrinsics + distortion for the raw frames passed to process().
/// dist_coeffs follows OpenCV: empty or 4/5/8 coefficients
/// [k1, k2, p1, p2, (k3), (k4,k5,k6)] (k3 is the 5th for the 5-element form).
struct MonoVoCamera {
  int width = 0;
  int height = 0;
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  std::vector<double> dist_coeffs;  ///< empty = no distortion (rectified input)
};

/// Optional per-frame dynamic-object box (task-30).  YOLO person/animal/vehicle
/// boxes etc.  Coordinates are xyxy in the RAW INPUT image pixel frame by
/// default (the same frame as the gray passed to process()); set normalized=true
/// to pass [0,1] normalized coordinates instead.  class_id is COCO-80 when the
/// caller has it (0=person, 1..8 vehicles, 14..23 animals); the engine does NOT
/// filter by class: it masks ALL boxes passed in.  Callers should pass only
/// classes they consider dynamic (see monoVoIsDynamicCocoClass).
struct MonoVoDynamicBox {
  float x1 = 0.0f, y1 = 0.0f, x2 = 0.0f, y2 = 0.0f;
  int class_id = -1;
  float score = 0.0f;
  bool normalized = false;
};

/// Convenience filter for COCO-80 ids that are almost always dynamic in an
/// indoor scene: person (0), bird..giraffe (14..23).  This is only a helper;
/// the engine masks whatever boxes are passed to it.  Vehicles (1..8) are NOT
/// included by default because on industrial/warehouse scenes a COCO detector
/// often mislabels static structures as "train"/"truck" (observed on EuRoC:
/// a blue gate labelled "train" with score 0.34) - passing such boxes masks
/// useful static structure.  Callers may pass their own dynamic classes
/// (forklift etc.) explicitly.  COCO has no "forklift" class.
bool monoVoIsDynamicCocoClass(int class_id);

struct MonoVoConfig {
  // ---- camera (required; validated in constructor) ----
  MonoVoCamera camera;

  // ---- feature tracking (Shi-Tomasi + KLT forward-backward) ----
  int target_features = 320;        ///< desired number of live 2D tracks
  double quality_level = 0.03;      ///< goodFeaturesToTrack quality
  int min_distance = 10;            ///< goodFeaturesToTrack min distance [px]
  int block_size = 7;               ///< goodFeaturesToTrack block size [px]
  int klt_win = 31;                 ///< KLT window size [px]
  int klt_max_levels = 4;           ///< KLT pyramid levels
  double fb_thresh_px = 5.0;        ///< KLT forward-backward consistency gate [px]
  int max_new_features_per_frame = 120;

  // ---- PnP-RANSAC / LM reprojection pose ----
  double pnp_reproj_px = 2.5;       ///< RANSAC reprojection threshold [px]
  double keep_reproj_px = 3.5;      ///< inlier gate after LM refinement [px]
  int pnp_min_inliers = 12;
  int pnp_ransac_iterations = 300;
  int min_tracked_features = 20;    ///< below this a frame is LOST

  // ---- two-view initialization (monocular, arbitrary scale) ----
  int init_min_frames = 2;          ///< minimum frame gap before trying init
  double init_ransac_thresh_px = 1.5;
  double init_min_inlier_ratio = 0.5;
  int init_min_points = 60;         ///< good triangulated points required
  int init_min_tracked = 40;        ///< surviving tracks required to keep the init reference
  double init_min_median_disparity_px = 15.0;  ///< parallax gate before findEssentialMat
  double init_min_tri_angle_deg = 3.0;         ///< median triangulation angle required
  int init_max_frames = 80;         ///< restart init reference after this many frames

  // ---- anchor-based triangulation / map growth ----
  int tri_min_anchor_gap_frames = 2;
  double tri_min_angle_deg = 2.0;
  double tri_max_reproj_px = 2.5;
  int tri_max_anchor_age = 60;      ///< drop unmapped tracks older than this
  double tri_min_depth = 0.05;      ///< world units
  double tri_max_depth = 200.0;     ///< world units

  // ---- failure handling ----
  int max_lost_frames = 3;          ///< consecutive LOST frames before auto reset

  // ---- optional dynamic-object masking (default OFF -> old behaviour) ----
  /// Extra pixels added around each dynamic box when building the mask
  /// (0 = exact box).  YOLO boxes are tight; 4-12 px can absorb jitter/edges.
  int dynamic_box_pad_px = 0;

  // ---- returned arrays (keep JNI payloads bounded) ----
  int max_features_output = 600;    ///< <=0: all tracked features
  int max_map_points_output = 256;  ///< <=0: all landmarks; else deterministic subset

  // ---- v2.0 local sliding-window bundle adjustment (default OFF -> 1.2 behaviour) ----
  bool enable_local_ba = false;
  int ba_window_frames = 24;        ///< last N tracked frames in the BA window (oldest fixed as gauge)
  int ba_every_n_frames = 2;        ///< run BA every N processed frames (when tracking)
  int ba_max_iterations = 4;
  double ba_huber_px = 2.0;         ///< Huber delta on reprojection residual norm [px]
  double ba_damping = 1e-3;         ///< LM damping added to pose/landmark normal blocks
  double ba_outlier_px = 20.0;      ///< skip observations with residual > this during BA

  // ---- v2.0 ORB keyframe relocalization (default OFF -> 1.2 behaviour) ----
  bool enable_relocalization = false;
  int reloc_keyframe_every_frames = 6;   ///< add a keyframe every N tracked frames
  int reloc_keyframe_max = 40;           ///< ring buffer size of keyframes
  int reloc_orb_features = 1000;
  float reloc_orb_scale_factor = 1.2f;
  int reloc_orb_levels = 8;
  int reloc_orb_fast_threshold = 20;
  double reloc_ratio = 0.80;             ///< Lowe ratio for ORB kNN matching
  int reloc_min_matches = 12;
  int reloc_min_inliers = 10;
  double reloc_reproj_px = 4.0;
  int reloc_max_keyframes_try = 10;      ///< try at most N keyframes per relocalization attempt
  /// v25.0: use an ikd-Tree over map_landmarks to rank relocalization candidate keyframes by
  /// spatial proximity to the last valid camera pose (then fall back to most-recent order).
  /// false reproduces the exact pre-v25 candidate order.
  bool enable_ikd_reloc_candidates = true;

  // ---- v2.2 loop-closure database recording (default OFF) ----
  // Records a persistent cross-segment loop keyframe DB (ORB kps/desc + 3D landmarks + pose +
  // segment_id + frame_idx) that survives auto-resets.  Candidate filtering / PnP verification /
  // Sim3 alignment / pose-graph optimization are performed by the offline post-processor
  // scripts/loop_closure_euroc.py; the engine itself does NOT yet apply loop corrections online.
  bool enable_loop_closure = false;
};

/// Dataset presets.  These are THE canonical configurations used by the host
/// CLI for the reported Isaac P0 / EuRoC MH01 results; Android should call the
/// same functions (or copy these exact values) so native defaults match the
/// host measurements.  Both are pure camera/algorithm settings (no GT).
///
///  monoVoPresetIsaac(): Isaac P0 warehouse_smoke_01 cam0
///      640x480, fx=fy=480, cx=320, cy=240, no distortion;
///      KLT win 31, FB 5 px, target 320; init: 10 px median flow, 2.0 deg,
///      40 points; anchor triangulation 2.0 deg / 2.5 px; max_lost_frames=5.
///  monoVoPresetEuroc(): EuRoC MH01_easy cam0 (raw images, distortion handled
///      inside the engine)
///      752x480, K/D from cam0/sensor.yaml; KLT win 41, FB 25 px, target 400;
///      init: 18 px median flow, 2.5 deg, 60 points; anchor triangulation
///      2.0 deg / 3.0 px; max_lost_frames=5.
MonoVoConfig monoVoPresetIsaac();
MonoVoConfig monoVoPresetEuroc();
/// v2.0 SLAM presets: same as above + local sliding-window BA + ORB keyframe
/// relocalization enabled.  Old presets stay 1.2-behaviour (for reproducible
/// A/B against the frozen task-15/task-30 results).
MonoVoConfig monoVoPresetIsaacSlam();
MonoVoConfig monoVoPresetEurocSlam();

/// 3D map point for display/visualisation (world coordinates, arbitrary scale).
struct MonoVoPoint3D {
  int id = -1;           ///< landmark id (0-based, stable within a map segment)
  float x = 0.0f, y = 0.0f, z = 0.0f;  ///< world position
  int observations = 0;  ///< number of frames in which it was an inlier / used
  int created_frame = -1;  ///< frame index where it was triangulated
  int segment_id = 0;    ///< map/world segment id (increments on auto reset)
};

/// Per-frame statistics (all cheap to serialize; no JSON in the engine).
struct MonoVoFrameStats {
  int frame_index = -1;
  int64_t timestamp_ns = 0;

  int klt_survived = 0;         ///< KLT+FB survivors before PnP filtering
  int tracked_features = 0;     ///< live 2D tracks returned for this frame
  int tracked_with_landmark = 0;///< live tracks that have a 3D landmark (after this frame)
  int pnp_correspondences = 0;  ///< mapped tracks given to PnP
  int pnp_inliers = 0;          ///< inliers after LM refinement + keep gate
  int new_features = 0;         ///< newly detected 2D features (anchor = this frame)
  int new_landmarks = 0;        ///< landmarks created by anchor triangulation this frame

  int map_points = 0;           ///< total landmarks currently in the map
  int init_attempt_frames = 0;  ///< frames elapsed in the current init segment (0 when not initializing)
  int total_init_frames = 0;    ///< cumulative INITIALIZING frames over the session
  int first_tracking_frame = -1;///< frame index of the first TRACKING pose (-1 if never)
  int resets_total = 0;         ///< automatic resets so far
  int init_restarts_total = 0;  ///< init reference restarts (not resets)
  bool reset_this_frame = false;
  bool lost_this_frame = false;

  // ---- reset segment diagnostics (task-30; diagnostic only) ----
  int segment_id = 0;           ///< current map/world segment (0 = first; +1 on each auto reset)
  int segment_start_frame = 0;  ///< frame index where the current segment's init reference started

  // ---- optional dynamic-object mask stats ----
  bool dynamic_mask_applied = false;  ///< true if boxes/mask actually applied this frame
  int dynamic_boxes_used = 0;         ///< boxes accepted after clipping/validation
  int dynamic_mask_px = 0;            ///< area of the union dynamic mask [px]
  int klt_rejected_dynamic = 0;       ///< KLT survivors dropped because inside the dynamic mask

  double reproj_rmse_px = 0.0;   ///< RMS reprojection error of PnP inliers
  double reproj_median_px = 0.0; ///< median reprojection error of PnP inliers
  double init_parallax_px = 0.0; ///< median feature displacement since init reference (if relevant)
  double init_tri_angle_deg = 0.0;///< median triangulation angle at the init attempt (if relevant)

  double process_ms = 0.0;       ///< total engine time for this frame
  double track_ms = 0.0;         ///< KLT tracking time
  double pnp_ms = 0.0;           ///< PnP-RANSAC/LM time
  double triangulation_ms = 0.0; ///< init / anchor triangulation time
  double dynamic_mask_ms = 0.0;  ///< building/applying the dynamic mask time

  // ---- v2.0 local BA stats (per frame; *_total are session counters) ----
  bool local_ba_ran = false;
  int ba_iterations = 0;         ///< iterations actually executed this frame
  int ba_poses = 0;              ///< optimized poses (window size - 1 fixed gauge)
  int ba_landmarks = 0;          ///< landmarks optimized this BA run
  int ba_observations = 0;       ///< observation residuals used this BA run
  double ba_cost_before = 0.0;   ///< Huber cost before BA
  double ba_cost_after = 0.0;    ///< Huber cost after BA
  double ba_ms = 0.0;            ///< BA time this frame
  int local_ba_runs_total = 0;
  double local_ba_ms_total = 0.0;

  // ---- v2.0 relocalization stats ----
  bool reloc_attempted = false;  ///< ORB relocalization attempted this frame
  bool relocalized = false;      ///< relocalization succeeded and pose recovered this frame
  int reloc_matches = 0;         ///< ORB matches used for the best candidate
  int reloc_inliers = 0;         ///< PnP inliers of the accepted relocalization
  int reloc_keyframes_checked = 0;
  double reloc_ms = 0.0;
  int reloc_attempts_total = 0;
  int reloc_successes_total = 0;
  double reloc_ms_total = 0.0;
  int keyframes_stored = 0;      ///< current keyframe DB size (relocalization)
  // ---- v25.0 ikd-Tree relocalization candidate decision stats ----
  bool reloc_ikd_used = false;      ///< this attempt: ikd spatial ranking produced >=1 prior keyframe
  int reloc_ikd_prior_kfs = 0;      ///< this attempt: tried keyframes ranked by ikd landmark hits
  int reloc_ikd_landmarks = 0;      ///< nearby landmarks used for ranking
  double reloc_ikd_ms = 0.0;        ///< time to build/query the per-attempt ikd index

  // ---- v2.1 map persistence / cross-session & prior-map recovery stats ----
  bool map_loaded = false;              ///< a prior map was loaded via loadMap()
  int map_loaded_landmarks = 0;         ///< landmarks loaded from prior map
  int map_loaded_keyframes = 0;         ///< keyframes loaded from prior map
  bool prior_reloc_attempted = false;   ///< this frame: prior-map ORB relocalization attempted
  bool prior_relocalized = false;       ///< this frame: prior-map relocalization succeeded & map adopted
  int prior_reloc_matches = 0;
  int prior_reloc_inliers = 0;
  int prior_reloc_kfs = 0;
  double prior_reloc_ms = 0.0;
  int prior_reloc_attempts_total = 0;
  int prior_reloc_successes_total = 0;
  double prior_reloc_ms_total = 0.0;
  int map_recoveries_total = 0;         ///< prior map adopted (init or LOST recovery)
  int loop_db_keyframes = 0;            ///< current persistent loop-closure DB size (v2.2)
};

/// Diagnostic record of one automatic reset and the APPROXIMATE transform used
/// to relate the new segment's world to the previous segment's world.
///
/// On auto reset the engine has NO reliable way to relocalise (no descriptors,
/// no old-map matching, no loop closure).  It records:
///     from_segment, to_segment, reset_frame, last_good_frame, gap_frames,
///     T_old_new := (R_old_new, t_old_new)  [new-segment camera coords -> old segment world]
/// where T_old_new is simply the last good T_wc of the old segment (i.e. it
/// ASSUMES the camera did not move between last_good_frame and the reset
/// reference frame, and it does NOT reconcile the arbitrary monocular scale of
/// the new segment).  Use it ONLY for diagnostics/dense-pipeline hints, never
/// as a loop-closure/accuracy-quality transform.  Chaining across resets
/// accumulates these assumptions.
struct MonoVoResetAnchor {
  int from_segment = -1;
  int to_segment = -1;
  int reset_frame = -1;
  int origin_frame = -1;        ///< frame of the new segment's init reference (world origin); may be > reset_frame after init restarts
  int last_good_frame = -1;
  int gap_frames = -1;          ///< origin_frame - last_good_frame (frames between last good old pose and new world origin)
  double R_old_new[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};  ///< row-major; p_old = R*p_new + t
  double t_old_new[3] = {0, 0, 0};
  bool approximate = true;      ///< always true: approximate, diagnostic only
};

/// Returned from MonoVoEngine::process() every frame.
struct MonoVoOutput {
  MonoVoState state = MonoVoState::Initializing;
  bool pose_valid = false;       ///< true ONLY when state == Tracking

  // T_wc (camera -> world): p_world = R_wc * p_cam + t_wc. Row-major R_wc.
  // If pose_valid == false the last valid pose is returned (identity if none).
  std::array<double, 9> R_wc{{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}};
  std::array<double, 3> t_wc{{0.0, 0.0, 0.0}};

  int frame_index = -1;
  int64_t timestamp_ns = 0;
  bool initialized = false;      ///< true after the first successful two-view init of the session

  // ---- reset/segment diagnostics (task-30) ----
  int segment_id = 0;            ///< current map/world segment; +1 on each auto reset (0 after manual reset())
  int segment_start_frame = 0;   ///< frame index of the current segment's initialization reference
  /// Approximate cross-reset anchor for the CURRENT segment: maps current
  /// segment camera coords to the PREVIOUS segment's world.  Available only
  /// after at least one auto reset (false in segment 0); approximate=true
  /// semantics, diagnostic only, not loop closure, not for accuracy use.
  bool approx_anchor_valid = false;
  std::array<double, 9> R_old_new{{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}};
  std::array<double, 3> t_old_new{{0.0, 0.0, 0.0}};

  /// Live tracked features, in RAW INPUT image pixel coordinates (u,v).
  /// Aligned with features2d_undistorted / feature_track_ids /
  /// feature_landmark_ids / feature_age_frames.  Capped by max_features_output.
  std::vector<cv::Point2f> features2d;
  /// Same features in the UNDISTORTED pinhole frame (identical if D empty).
  std::vector<cv::Point2f> features2d_undistorted;
  std::vector<int> feature_track_ids;     ///< persistent 2D track id
  std::vector<int> feature_landmark_ids;  ///< landmark id, or -1 if the track has no 3D yet
  std::vector<int> feature_age_frames;    ///< number of frames this track has been alive
  std::vector<unsigned char> feature_has_landmark;  ///< 1 if mapped (parallel)

  /// Subset of the 3D map for visualisation; stats.map_points is the full size.
  /// Deterministic stride subset when max_map_points_output < map size.
  std::vector<MonoVoPoint3D> map3d;

  MonoVoCamera camera;          ///< config camera echo (raw input model)
  std::array<double, 9> geometry_K{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};  ///< 3x3 row-major intrinsics actually used internally (undistorted pinhole frame)

  MonoVoFrameStats stats;
  std::string message;          ///< only filled for Error / noteworthy events (may be empty)
};

/// Self-developed pure monocular feature-reprojection VO engine.
///
/// Usage:
///   MonoVoConfig cfg; cfg.camera = {...}; ...
///   MonoVoEngine engine(cfg);
///   while (frame) {
///     MonoVoOutput out = engine.process(gray, ts_ns);
///     if (out.pose_valid) { use out.R_wc / out.t_wc; }
///     draw out.features2d / out.map3d;
///   }
class MonoVoEngine {
 public:
  /// Validates config (intrinsics, sizes, thresholds); throws std::invalid_argument
  /// on invalid config (e.g. fx<=0, zero image size, negative thresholds).
  /// Never reads any file or IMU.
  explicit MonoVoEngine(const MonoVoConfig& config);
  ~MonoVoEngine();
  MonoVoEngine(MonoVoEngine&&) noexcept;
  MonoVoEngine& operator=(MonoVoEngine&&) noexcept;
  MonoVoEngine(const MonoVoEngine&) = delete;
  MonoVoEngine& operator=(const MonoVoEngine&) = delete;

  /// Process one grayscale frame (CV_8UC1, width x height as configured), with
  /// a timestamp in nanoseconds (only stored/passed through; timestamps are
  /// NOT used for dynamics and never compared with GT).  Synchronous.
  /// Never throws for bad input: returns state=Error with message set and
  /// pose_valid=false.  Consecutive valid frames continue from the state.
  MonoVoOutput process(const cv::Mat& gray, std::int64_t timestamp_ns);

  /// Same as process(gray, ts), with optional per-frame dynamic-object boxes
  /// (YOLO person/animal/vehicle detections).  Features inside the boxes are
  /// excluded from Shi-Tomasi detection, KLT tracking, PnP and triangulation
  /// (and from two-view initialization).  An EMPTY vector is identical to
  /// process(gray, ts) (no mask; old behaviour bit-for-bit).  Pixel xyxy in
  /// the same raw image frame as `gray` (or normalized [0,1] if box.normalized).
  /// Boxes are expanded by config.dynamic_box_pad_px and clipped to the image.
  /// If boxes are passed, the mask is built per frame; stale boxes (YOLO runs
  /// asynchronously) are the caller's responsibility (hold the last boxes;
  /// padding helps).
  MonoVoOutput process(const cv::Mat& gray, std::int64_t timestamp_ns,
                       const std::vector<MonoVoDynamicBox>& dynamic_boxes);

  /// Same as above with a caller-supplied dynamic mask (CV_8UC1, same size as
  /// gray; non-zero pixels = dynamic/excluded), e.g. segmentation/binary mask.
  /// An empty mask Mat is identical to process(gray, ts).  Passing a mask and
  /// boxes is not supported (use one of the two overloads); a wrong-size/non-
  /// CV_8UC1 mask returns state=Error.  Mask is applied to detection, KLT,
  /// PnP, triangulation and two-view init exactly like boxes.
  MonoVoOutput process(const cv::Mat& gray, std::int64_t timestamp_ns,
                       const cv::Mat& dynamic_mask);

  /// Full reset of the current session: clears map, tracks, pose and all
  /// counters (frame index restarts at 0); next valid frame starts a new
  /// initialization segment.  Does NOT change the config.  Thread-affine.
  void reset();

  /// Snapshot of the active config.
  const MonoVoConfig& config() const;
  /// True after the first successful initialization of the session.
  bool initialized() const;
  /// Number of landmarks currently in the map.
  int landmarkCount() const;
  /// Number of frames processed since construction / last reset().
  int frameCount() const;
  /// Number of automatic resets since construction / last reset().
  int resetsTotal() const;
  /// History of automatic resets with approximate cross-segment anchors
  /// (diagnostic only; see MonoVoResetAnchor).  Cleared by manual reset().
  std::vector<MonoVoResetAnchor> resetAnchors() const;
  /// Last error message (empty if none); informational.
  std::string lastError() const;

  // ---- v2.1 map persistence (binary; landmarks + ORB keyframe DB) ----
  /// Save the current map (landmarks + ORB keyframes + segment/next-id metadata) to a binary file.
  /// Only the currently-built map is saved.  Returns false and fills *error on I/O or empty map.
  bool saveMap(const std::string& path, std::string* error = nullptr) const;
  /// Load a saved map as the "prior map".  It is adopted automatically on relocalization:
  /// at INITIALIZING (first frames of session/reset) and on LOST before auto-reset.
  /// Loading does not modify the current map.  Requires enable_relocalization=true for use.
  bool loadMap(const std::string& path, std::string* error = nullptr);
  /// Explicit attempt: relocalize `gray` against the loaded prior map; on success adopt the
  /// prior map as current map, seed tracking and set state Tracking.  (process() also tries
  /// the prior map automatically at the start of a session/reset and on LOST.)
  bool relocalizeFromMap(const cv::Mat& gray, MonoVoOutput* out = nullptr);
  // ---- v2.2 loop-closure DB (binary "MOEV2LOOP" v1; all segments incl. before resets) ----
  bool saveLoopDB(const std::string& path, std::string* error = nullptr) const;

 private:
  MonoVoOutput processImpl(const cv::Mat& gray, std::int64_t timestamp_ns,
                           const std::vector<MonoVoDynamicBox>* dynamic_boxes,
                           const cv::Mat* dynamic_mask);
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace mono_vo
}  // namespace xunjing
