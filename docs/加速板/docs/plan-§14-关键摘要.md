## 14. 关键论文摘要全文（人工核对用）

> 原始文本：`data/arxiv/_key_abstracts.txt`；检索清单：`arxiv-检索-2026-12-08.md`

### Viewpoint-Agnostic Manipulation Policies with Strategic Vantage Selection

`http://arxiv.org/abs/2506.12261v2`

**相关性**：与"选视角 vs 规范化"直接相关

Since vision-based manipulation policies are typically trained from data gathered from a single viewpoint, their performance drops when the view changes during deployment. Naively aggregating demonstrations from numerous random views is not only costly but also known to destabilize learning, as excessive visual diversity acts as noise. We present Vantage, a viewpoint selection framework to fine-tune any pre-trained policy on a small, strategically set of camera poses to induce viewpoint-agnostic behavior. Instead of relying on costly brute-force search over viewpoints, Vantage formulates camera placement as an information gain optimization problem in a continuous space. This approach balances exploration of novel poses with exploitation of promising ones, while also providing theoretical guarantees about convergence and robustness. Across manipulation tasks and policy families, Vantage consistently improves success under viewpoint shifts compared to fixed, grid, or random data selection strategies with only a handful of fine-tuning steps. Experiments conducted on simulated and real-world setups show that Vantage increases the task success rate by 25% for diffusion policies, and yields robust gains in dynamic-camera settings.

### Reading Geometric Anchors: Viewpoint Generalization in Imitation Learning for Robotic Manipulation with RGB-Only Deployment

`http://arxiv.org/abs/2611.32162v1`

**相关性**：RGB-only 部署下的视角泛化 + 几何锚点

Moving the camera changes where objects appear in an image, challenging RGB-based imitation learning. A common strategy pairs synthesized views with the same demonstrated action, but ignores supporting physical correspondence across views. By predicting depth with camera calibrations, 3D policies may handle it yet suffer the issue of varied observed point sets. To address these limitations, we propose ReGeoAnch, a geometry-anchored imitation learning framework for viewpoint generalization. Specifically, we build global anchors in the robot base frame and local anchors in the gripper frame, providing shared physical references across viewpoints. Furthermore, Decoupled Appearance-Guided Geometric Readout uses Point-to-Anchor Aggregation (PAA) to obtain comparable and stable geometry around anchors beyond pointwise correspondence. A controllable and decoupled information flow, Anchor-to-Policy Readout (APR), leverages complementary visual and geometric information and supports viewpoint generalization: view-dependent appearances are queried by view-invariant robot state to select task-relevant anchors, with geometric values alone to form the final readout. We further introduce Cross-View Readout Consistency to align the directions of policy readouts from paired source and synthesized target views. Experiments on 12 manipulation tasks across MetaWorld and ManiSkill3 demonstrate improved viewpoint generalization over baseline policies.

### ViewPACT: Multi-View Geometric Augmentation and Pose-Action Co-Training for Viewpoint-Robust Manipulation

`http://arxiv.org/abs/2611.29068v1`

**相关性**：多视几何增强 + 位姿-动作联合训练；指出 proprioception 是捷径

Image policies are scalable but remain brittle to camera viewpoint changes. On LIBERO, we identify proprioception as an input shortcut: masking robot states sharply degrades several policies, while retraining from images alone recovers much of the loss. We introduce ViewPACT, an image policy trained with privileged geometric supervision. Auxiliary objectives recover end-effector and task-relevant object poses in the camera frame, while deployment requires only RGB observations. Joint geometric supervision improves mean simulation success from 37.4% to 78.4% under unseen external-camera viewpoints, with more modest gains under separately evaluated object, scene, and camera-intrinsic shifts. Across four real-robot tasks, combining simulated and real-image geometric supervision achieves 68.1% mean success, versus 3.1% for fixed-view behavior cloning and 30.6% for the strongest evaluated alternative. These results support geometric supervision for viewpoint robustness in the evaluated fixed-view demonstration setting.

### The Illusion of Success: Why Valid Demonstrations Break Visuomotor Policies

`http://arxiv.org/abs/2612.10781v1`

**相关性**：成功示范仍会让策略在新视角下冻结

Task success is the standard filter for keeping robot demonstrations. Yet successful demonstrations can still make strong visuomotor policies freeze in place or fail under new camera views. Our key insight is that task success verifies only open-loop action completion and leaves closed-loop visual observations unchecked. In this paper, we move beyond outcome-only filtering to formalize closed-loop reliability, revealing why outcome-valid demonstrations still break visuomotor policies and establishing principled criteria to prevent these failures. In time, a pause reaching one action-chunk execution window pairs a still image with zero motion. Executing zero motion leaves the image unchanged, locking the robot in a Freezing Trap. In space, generalizing to large camera shifts requires both true 3D perspective and object visibility. While 2D edits lack 3D parallax, naive 3D re-rendering preserves physical success yet clips key objects out of frame, leaving the policy visually blind. We introduce an annotation-free framework combining pause trimming, visibility-guarded viewpoint re-rendering, and test-time sampling with no new data. During offline curation, pause trimming keeps pauses below the execution window, and viewpoint re-rendering rejects 3D views clipping key objects. At deployment, test-time sampling draws multiple action chunks from frozen weights to escape residual freezing without retraining. Experiments across LIBERO, LIBERO-Plus, RoboCasa365, and a physical Franka FR3 arm show that our framework eliminates the Freezing Trap across $π_{0.5}$, GR00T N1.7, and OpenWAM, surpasses native baselines under severe camera shifts, and delivers consistent gains in real-human teleoperation and physical manipulation. Code will be released soon.

### VM-VLA: Viewpoint-Robust Monocular Vision-Language-Action Model via Multi-View Representation Learning

`http://arxiv.org/abs/2612.10381v1`

**相关性**：单目 VLA 的视角鲁棒性

Monocular Vision-Language-Action (VLA) policies offer a simple and deployable interface for robot manipulation, requiring only a single RGB image at inference time. However, they remain highly sensitive to camera viewpoint changes. Even when the scene and language instruction remain unchanged, shifts in camera pose can substantially degrade task performance. This sensitivity arises because fixed-view demonstrations can encourage policies to rely on view-specific appearance cues. We propose VM-VLA, a viewpoint-robust monocular VLA framework that leverages multi-view information during training while preserving the standard single-image inference interface. VM-VLA increases viewpoint diversity through novel-view observations generated by a pretrained 3D foundation model, encourages geometry-aware representations with cross-view reconstruction, and conditions action prediction on coarse relative viewpoint changes. Together, these training signals enable a monocular policy to benefit from multi-view geometric cues without requiring additional cameras at test time. Across two simulation benchmarks and real-world robot experiments, VM-VLA consistently improves performance under the original camera viewpoint, as well as robustness to unseen viewpoints, outperforming existing VLA baselines while retaining the simplicity of standard monocular VLA inference.

### VG-GP: Uncertainty-Gated Visuo-Geometric Memory for Negative-Transfer-Resistant Grasp Adaptation

`http://arxiv.org/abs/2611.31826v1`

**相关性**：高度图 + 不确定度门控的抓取适应

Pretrained antipodal grasping networks generalize well to canonical shapes but frequently fail zero-shot on novel objects with irregular mass distributions, thin rims, or unfamiliar handles. While episodic experience memory adapts a frozen base policy without retraining, naive retrieval suffers from visual appearance bias, negative transfer from overriding working base grasps, and degenerate closed-loop acquisition. We present VG-GP, a plug-and-play Visuo-Geometric Gaussian Process memory framework for closed-loop $SE(2)$ residual grasp transfer. First, we fuse color-invariant surface-normal DINOv2 features, canonical $SE(2)$ gripper-aligned 3D local heightmaps, and contact-geometry descriptors under a product kernel with Automatic Relevance Determination (ARD) lengthscales learned strictly on source objects. Second, we model the joint posterior over the base grasp and candidate $SE(2)$ alternatives, overriding the base policy only when the joint-covariance Lower Confidence Bound (LCB) clears a risk-sensitive threshold. Third, an online counterfactual curation gate using single-record necessity and sufficiency interventions quarantines source experiences causing negative transfer. Fourth, we close the acquisition loop via Bayesian Expected Improvement (EI) over equal-budget $SE(2)$ probes. Across 42 disjoint YCB objects in ManiSkill3 (20 source, 12 development, 10 held-out test), VG-GP wraps a pretrained GR-ConvNet base policy and raises physical lift rate across all 22 unseen objects from 38.6% (34/88) to 53.4% (47/88) with zero regressions (+13 rescues, 0 losses; object-clustered 95% CI [+6.8%, +22.7%], exact McNemar $p = 0.00024$). On the 10 held-out objects, EI active acquisition reaches 45.0% (18/40 vs. 32.5% base, 5/7 of oracle headroom), achieves 55.0% probe divergence over passive fallback, and monotonically reduces epistemic uncertainty.
