# GPD 算法原理图：生图提示词

对应图片：`候选/06-apidock-gpt-image-2.png`

存放位置：`/ws/docs/配图/gpd算法原理图/`

> 该提示词用于记录生成过程。后续单个术语解释图，另建主题目录，不覆盖本图。

Generate one standalone 16:9 horizontal Chinese article illustration.

Visual DNA: Pure white background. Minimalist black hand-drawn line art. Slightly wobbly pen lines. Lots of empty white space. Sparse red, orange, and blue handwritten Chinese annotations. Clean absurd product-sketch feeling. No gradients, no shadows, no paper texture, no complex background, no commercial vector style, no cute mascot poster, no children's illustration, no realistic UI, no PPT infographic look.

Recurring IP character required: 小黑, a small solid-black absurd creature with white dot eyes, tiny thin legs, blank serious expression, slightly uneven hand-drawn body shape. 小黑 must perform the core conceptual action, not decorate the scene. Serious, deadpan, slightly bizarre, not cute.

Theme: GPD（Grasp Pose Detection）从三维点云搜索并评分双指夹爪 6-DOF 抓取位姿的算法原理。

Structure type: Workflow with one continuous hand-drawn machine metaphor, not a formal flowchart.

Core idea: 不认识物体类别，也不需要 CAD；GPD 在点云的局部几何上试探大量夹爪姿态，过滤不可行候选，把有效候选变成 15 通道抓取描述图，再由 CNN 评分，选择高分且不重复的最终抓取。

Composition: 横版画面中间是一台稀疏的“局部几何试探台”，由左向右自然延伸但不要使用规整方框和网格。左侧少量黑色点组成一团 3D 点云，旁边写“PCD 点云”。小黑戴着极简护目镜，正用细手把一枚带法向小箭头的点云点放进一个小型“局部取景环”，旁边有蓝色短注“局部几何”。取景环后面，小黑亲自转动一个奇怪的旋钮，让 3 个半透明的黑色双指夹爪姿态在同一局部点云上试探，形成少量重叠姿态线；橙色细线表示搜索方向。一个红色小闸门挡住明显不合适的夹爪，旁边仅写“几何过滤”，不要堆很多节点。

画面中央偏右，小黑把通过闸门的一副夹爪压在一张由三个小投影组成的白色“抓取底片”上，底片上只画简化的点云切片和通道纹理，蓝色手写标注“15 通道图”。再右侧，小黑坐在一个没有屏幕的黑色小评分秤旁，把候选放上秤，红色小刻度写“score”；秤的另一端升起一个高分候选。最右侧只保留一个清楚的双指夹爪姿态包住一个小物体，橙色短箭头指向它，红色短标注“高分抓取”，蓝色小注“6-DOF”。最终抓取不是机器人手臂照片，而是手绘夹爪姿态和坐标轴箭头。

Use a few floating rejected paper scraps under the red gate labeled “不可行” and a small pile of selected pose cards near the final output labeled “去重”。 Keep these as sparse visual hints, not a diagram. Let 小黑’s body partly lean into the local viewing ring and physically operate both the rotation knob and scoring scale, so character action explains the algorithm.

Suggested labels, exactly short and sparse: “PCD 点云” / “局部几何” / “几何过滤” / “15 通道图” / “score” / “去重” / “高分抓取” / “6-DOF”. Render labels as handwritten Chinese, with no title in top-left.

Color use: Black for main line art, point cloud, character, clamp, and objects. Orange only for search/flow arrows and final direction. Red only for rejected candidates, score emphasis, and final result. Blue only for local geometry, descriptor, and 6-DOF notes.

Constraints: One image explains one core structure. Main subject around 45%-55% of canvas. Preserve at least 35% blank white space. At most 8 short labels. Do not write “流程图”, “系统架构图”, “算法原理图”, or any title. Do not make formal boxes, dense arrows, UI, or a course slide. Invent this fresh local-viewing-ring and scoring-scale metaphor; do not copy prior examples. Clear within one second, strange but clean, technical but not childish. Ensure pure white background and 16:9 horizontal composition.
