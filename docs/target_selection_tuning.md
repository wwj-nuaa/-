# 多目标装甲板选择与调参

本文说明 `TargetSelector` 的目标选择逻辑、相关参数的含义以及调参方法。该模块解决的是：
检测器每帧可能返回多个装甲板，而主程序不能简单地把置信度最高的一个直接交给预测器，
否则置信度的小幅波动就会造成瞄错目标或云台来回摆动。

## 1. 数据流

```text
海康 MVS 图像
    └─ ArmorDetector::detect() 返回全部装甲板
        └─ TargetSelector::select() 选出 0 或 1 个当前目标
            └─ ArmorTrajectoryPredictor::update() 滤波并生成瞄准点
                └─ GimbalController::update() 生成云台指令
```

关键文件：

| 文件 | 作用 |
| --- | --- |
| `include/infantry_aim/target_selector.hpp` | `TargetSelector`、`TargetSelection` 接口 |
| `src/target_selector.cpp` | 搜索、锁定、预测位置关联、重新捕获 |
| `include/infantry_aim/armor_trajectory_predictor.hpp` | 新增不含预测延迟的 `match_prediction()` |
| `src/main.cpp` | 主流程接入选择器，并在切换目标时复位预测器和控制器 |
| `tests/target_selector_test.cpp` | 锁定保持、门限内最近邻关联、跨帧保持、重新捕获等单测 |

`camera_predictor_test` 和 `offline_video_predictor_test` 也接入了相同的选择逻辑，
画面中绿色框是当前被选中的目标，黄色框是预测位置。

## 2. 选择逻辑

### 2.1 搜索与捕获

当前没有锁定目标时：

1. 对每个检测计算捕获得分：

   ```text
   center_quality = 1 - min(1, 检测中心到画面中心的距离 / 画面半对角线)
   score = (center_weight * center_quality
           + confidence_weight * clamp(confidence, 0, 1))
           / (center_weight + confidence_weight)
   ```

2. 取分数最高的检测作为候选；分数必须不低于 `acquire_score_threshold`。
3. 候选必须在连续帧内保持在 `candidate_stability_distance_px` 以内，
   连续次数达到 `acquire_confirm_frames` 后才真正锁定。
4. 捕获成功后复位预测器和控制器，避免把之前残留的速度带入新目标。

置信度主要用于捕获阶段，且权重默认只有 30%。锁定关联中只有在两个检测与预测位置的距离差不超过 1 像素时，才用捕获得分做平局裁决；置信度不会用于在明显不同的检测之间切换。

### 2.2 锁定与关联

存在锁定目标时：

1. 用 `ArmorTrajectoryPredictor::match_prediction(timestamp_s)` 得到**当前帧采集时刻**的预测位置。
   该接口不额外加 `prediction_delay_s`；用于最终瞄准的 `predict_target()` 才会加预测延迟。
2. 计算动态关联门限：

   ```text
   gate = min(predictor.max_match_distance_px,
              min(association_gate_base_px, predictor.max_match_distance_px)
              + association_gate_speed_factor * 预测位移
              + association_gate_size_factor * 预测装甲板平均边长)
   ```

   其中 `预测位移` 是预测中心与上一次匹配检测中心的距离。
3. 门限内选择离预测中心最近的检测；距离差不超过 1 像素时用捕获得分作为平局裁决。
4. 匹配成功就保持锁定，即使另一个检测的置信度更高也不会切换。
5. 没有任何检测在门限内时，本帧返回为空，预测器继续外推，最长持续
   `predictor.max_lost_s`。

### 2.3 丢失与重新捕获

只要预测器还能外推，选择器就保持原来的锁定目标；因此短暂漏检或遮挡不会立刻换目标。
当 `match_prediction()` 返回空（预测器未初始化或已经超过 `max_lost_s`），选择器才释放锁定，
复位预测器和控制器，再按照“搜索与捕获”流程重新选目标。

实际换目标的时间大致是：

```text
max_lost_s（预测器过期时间）
+ acquire_confirm_frames 个候选确认帧
```

`main.cpp` 只有在 `mode=2` 且 `data_valid=true` 时才运行选择器；其他状态会同时复位
选择器、预测器和控制器。

## 3. 配置示例

下列配置位于 `configs/infantry.yaml`。`selector` 节点可以省略，省略时使用代码中的默认值。

```yaml
selector:
  center_weight: 0.7
  confidence_weight: 0.3
  acquire_score_threshold: 0.20
  acquire_confirm_frames: 2
  candidate_stability_distance_px: 80.0
  association_gate_base_px: 48.0
  association_gate_speed_factor: 1.5
  association_gate_size_factor: 0.5
```

相关但属于 `predictor` 的配置：

```yaml
predictor:
  prediction_delay_s: 0.03
  max_lost_s: 0.10
  alpha: 1.0
  beta: 1.0
  max_match_distance_px: 160.0
```

## 4. 参数说明

| 参数 | 默认值 | 作用 | 调参影响 |
| --- | --- | --- | --- |
| `selector.center_weight` | `0.7` | 捕获得分中“靠近画面中心”的权重 | 调大：更倾向于先锁靠近准星的目标；调小：更看重置信度 |
| `selector.confidence_weight` | `0.3` | 捕获得分中置信度的权重 | 调大：优先高置信度目标；过高会让远处低质目标或误检抢锁 |
| `selector.acquire_score_threshold` | `0.20` | 捕获得分下限，范围 `[0,1]` | 调高：减少弱目标误捕获；调低：更容易锁到边缘或低置信度目标 |
| `selector.acquire_confirm_frames` | `2` | 候选需要连续确认的帧数 | 调高：抗单帧误检更强，但重新捕获更慢；设为 1 可立即捕获 |
| `selector.candidate_stability_distance_px` | `80.0` | 连续两帧候选中心视为同一目标的最大距离 | 调小：更严格，快速移动的目标可能迟迟无法捕获；调大：容易用不同目标凑够确认帧 |
| `selector.association_gate_base_px` | `48.0` | 关联门限的基础半径 | 调大：更不容易丢锁，但可能把邻近目标或另一块装甲板关联进来；调小：抗跳变更强，但易丢锁 |
| `selector.association_gate_speed_factor` | `1.5` | 按预测位移放大关联门限的系数 | 调大：适合快速移动目标；过大会放宽跳变约束 |
| `selector.association_gate_size_factor` | `0.5` | 按装甲板尺寸放大关联门限的系数 | 大目标（近距）自动获得更大门限；调大对近距更宽容但更易误关联 |
| `predictor.max_match_distance_px` | `160.0` | 选择器关联门限的硬上限，也是预测器自身的跳变重置阈值 | 调大：允许更大残差，容易把新目标当旧目标；调小：更安全但快速目标容易重置 |
| `predictor.max_lost_s` | `0.10` | 目标丢失后保持锁定并外推的最长时间 | 调大：遮挡时更稳，但更久地瞄准外推位置且换目标更慢；调小：换目标更快但漏检更容易丢锁 |
| `predictor.prediction_delay_s` | `0.03` | 最终瞄准外推时间，不再用于关联 | 按“曝光到执行”的完整延迟标定；未覆盖的延迟会导致系统性落后 |
| `predictor.alpha` / `predictor.beta` | `1.0` / `1.0` | Alpha-Beta 滤波增益，同时影响 `match_prediction()` 的速度估计 | `beta` 越大速度对检测噪声越敏感；关联门限的预测位移会随速度噪声变化 |

注意：

- 名称带 `_px` 的参数依赖图像分辨率和帧率，换分辨率后应重新评估。
- 选择器的关联门限不会超过 `predictor.max_match_distance_px`；超过该值的检测不会让预测器重置。
- `acquire_score_threshold` 从 YAML 读取，必须在 `[0,1]` 内，否则配置校验会失败。
- `selector` 节点不存在时使用上表默认值；存在但个别字段缺失时，该字段使用默认值。

## 5. 推荐调参流程

### 5.1 准备

1. 先确认检测器本身稳定，记录分辨率、帧率、曝光和敌方颜色。
2. 准备包含以下场景的离线视频或实机场景：
   - 画面内同时出现两个或更多装甲板；
   - 两个目标的置信度交替变化；
   - 当前目标短暂被遮挡再出现；
   - 目标横向快速移动；
   - 同一机器人两块装甲板交替可见。
3. 使用 `camera_predictor_test` 或 `offline_video_predictor_test` 观察：
   - 绿色框表示被选中的当前目标；
   - 黄色框表示预测位置；
   - 左上角显示当前控制指令。

### 5.2 先保证“不误切换”

目标是：同一目标被稳定检测时，绿色框始终跟着它移动，即使另一个目标的置信度更高。

- 如果锁定后仍会因为置信度变化被换掉，先检查是否其实**丢锁**了：
  - 目标移动超出关联门限：调大 `association_gate_base_px` 或 `association_gate_speed_factor`；
  - 目标短暂漏检后预测器过期：调大 `predictor.max_lost_s`；
  - 检测中心抖动大：检查 `predictor.beta`，或适当调小 `association_gate_size_factor`。
- 如果两个邻近目标之间来回跳：
  - 调小 `association_gate_base_px`、`association_gate_speed_factor`；
  - 同时确认 `predictor.max_match_distance_px` 没有过大；
  - 若两块装甲板属于同一机器人，当前的装甲板级选择无法完全区分，需后续做机器人级聚类。

### 5.3 再保证“能锁上、能及时换”

- 对准目标却迟迟不锁定：调低 `acquire_confirm_frames`，或检查 `acquire_score_threshold`、`candidate_stability_distance_px` 是否过严。
- 容易锁到画面边缘或远处的高置信度误检：调高 `center_weight`、调低 `confidence_weight`，必要时调高 `acquire_score_threshold`。
- 目标丢失后换目标太慢：先减小 `predictor.max_lost_s`，再考虑减小 `acquire_confirm_frames`；不要只靠放大门限加速切换。
- 目标丢失后换目标太快、偶发漏检就换：反向调整，增大 `max_lost_s` 或 `acquire_confirm_frames`。

### 5.4 最后处理快速目标与预测误差

- 快速移动目标频繁丢锁：先检查 `predictor.prediction_delay_s` 是否覆盖了实际曝光、识别和通信延迟，再适当增大 `association_gate_speed_factor`。
- 预测位置飘移或画面上跳动明显：检查 `predictor.alpha`/`predictor.beta`。当前默认 `1.0/1.0` 几乎没有平滑，检测噪声会被放大；一般可以从降低 `beta` 开始试验。
- 只在门限边缘反复丢失/重新捕获时，优先提高 `association_gate_base_px` 或改进滤波器，而不是无限提高 `max_match_distance_px`。

## 6. 验证方法

### 6.1 单测

构建后至少运行：

```bash
ctest --test-dir build --output-on-failure -R "target_selector_test|armor_trajectory_predictor_test"
```

`target_selector_test` 覆盖：

- 捕获需要连续确认，捕获后需要复位下游；
- 锁定后门限内选择离预测位置最近的检测，而不是最高置信度；
- 短时漏检时保持锁定；
- 预测器过期后释放锁定并重新捕获；
- 候选位置跳变时不会靠不同目标凑满确认帧；
- 捕获得分低于阈值时不会锁定。

### 6.2 可视化验证

```bash
./build/offline_video_predictor_test --config configs/infantry.yaml testdata/videos/your_video.mp4
./build/camera_predictor_test --config configs/infantry.yaml
```

重点观察：

- 绿色框是否稳定停留在当前目标上，不随置信度波动跳动；
- 短暂遮挡时是否先保持原目标再重新捕获；
- 换目标是否发生在 `max_lost_s` 加确认帧之后，而不是单帧误检之后；
- 切换目标时左上角角速度是否没有突然饱和到限幅值。

## 7. 已知限制

- 目前是**装甲板级**选择，不是机器人级轨迹；同一机器人的两块装甲板同时可见时，
  如果另一块板进入了关联门限，仍可能被当作同一跟踪目标处理。需要彻底解决时，
  应在 `TargetSelector` 之上增加机器人级分组（按位置、尺寸、历史轨迹聚类）。
- 锁定期间不会主动挑战当前目标：即使另一个目标更靠近画面中心，只要当前目标仍在
  关联门限内就不会切换。这是为了稳定性做的取舍；若需要主动切换，可增加带连续确认
  和冷却时间的 challenger 规则。
- `max_lost_s` 内仍会向外推位置保留指令；如果策略上要求目标一丢失就停止输出，
  需要另行调整丢失策略。
- 选择器只在图像平面工作，不估计深度，也不利用云台姿态做世界坐标系关联。
- 门限和候选稳定距离使用像素，换分辨率/视场角后需要重新调参。
- `target_selector_test` 使用配置默认值之外的测试参数，修改默认配置不会改变单测预期。
