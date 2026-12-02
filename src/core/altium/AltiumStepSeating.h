#pragma once

#include <QByteArray>
#include <QPointF>
#include <QString>

#include <vector>

namespace EasyKiConverter {

/**
 * @brief 三维模型的水平切片顶点（STEP 原始坐标系，毫米）。
 */
struct AltiumStepPoint {
    double x = 0.0;  ///< X 坐标（毫米）。
    double y = 0.0;  ///< Y 坐标（毫米）。
    double z = 0.0;  ///< Z 高度（毫米）。
};

/**
 * @brief 模型放置的平面投影框架：Altium 按 ROTX/ROTY/ROTZ 旋转 STEP 网格后再加
 *        XY 平移，故渲染坐标 = M·p_step + t（M 为三轴旋转矩阵的 2×2 左上块）。
 * @details 孔、脚、网格中心都只在各自的平面里比较；把封装焊盘坐标投回 STEP
 *          坐标系必须用 M⁻¹，否则绕 Z 轴旋转过的模型（EasyEDA 常配 90/270）
 *          的脚图案会与孔图案正交——脚看起来“在孔里”只是方形图案的巧合。
 *          ROTX/ROTY=180 使 M 成为反射（mirrored=true）：手性反转，XY 投影仍
 *          正确，但 Z 被翻转，下降首触的“板下”语义不再适用（调用方须改用
 *          包围盒底面规则）。
 */
struct AltiumModelFrame {
    double a = 1.0;  ///< M[0][0]。
    double b = 0.0;  ///< M[0][1]。
    double c = 0.0;  ///< M[1][0]。
    double d = 1.0;  ///< M[1][1]。
    bool mirrored = false;  ///< det(M) < 0（绕 X 或 Y 轴 180° 翻转所致）。

    QPointF toRender(const QPointF& point) const;    ///< STEP 坐标 → 渲染平面坐标。
    QPointF toStep(const QPointF& point) const;      ///< 渲染平面坐标 → STEP 坐标。
    double angleToStep(double renderDeg) const;      ///< 方向角逆投影（度 → 度）。
};

/**
 * @brief 通孔在模型坐标系中的几何形状（毫米）。
 */
struct AltiumSeatingHole {
    /**
     * @brief 孔形状类型。
     */
    enum class Shape {
        Circle,  ///< 圆孔。
        Slot,    ///< 槽孔（胶囊形：线段 + 两端半圆）。
        Square,  ///< 方孔。
    };

    QPointF center;  ///< 孔中心（模型 STEP 坐标系，毫米）。
    double radius = 0.0;  ///< 钻孔半径（毫米）；方孔为半边长。
    Shape shape = Shape::Circle;  ///< 孔形状。
    double segmentHalfLength = 0.0;  ///< 槽孔中心线段半长（毫米）；圆孔为 0。
    double rotationDeg = 0.0;  ///< 孔轴线旋转角（模型坐标系，度）；方孔/槽孔使用。
};

/**
 * @brief 孔通行 seating 的结果。
 */
struct AltiumSeatingResult {
    bool valid = false;  ///< 是否找到坐面（存在不可穿孔的触板切片）。
    double seat = 0.0;  ///< 坐面 Z（毫米）：下降时最先触板的切片高度。
};

/**
 * @brief SMD 焊盘矩形（Altium 渲染坐标系，毫米）。
 */
struct AltiumSmdPadRect {
    QPointF center;      ///< 焊盘中心。
    double halfX = 0.0;  ///< 焊盘局部 X 向半宽。
    double halfY = 0.0;  ///< 焊盘局部 Y 向半宽。
    double rotDeg = 0.0; ///< 焊盘旋转角（渲染系，度，逆时针）。
    bool round = false;  ///< 圆形焊盘（半径 = halfX，忽略旋转角）。
};

/**
 * @brief SMD「端子 ↔ 焊盘」自检结果（只报告，不改变放置）。
 */
struct AltiumSmdTerminalCheck {
    bool skipped = false;         ///< 接触带太稀疏，无法可信判定（如球栅切点）。
    std::size_t padsTotal = 0;    ///< 参与判定的焊盘数。
    std::size_t padsTouched = 0;  ///< 当前朝向下被接触带触及的焊盘数。
    int altDeg = 0;               ///< 最优替代轴向朝向 ΔROTZ（90/180/270）；无更优为 0。
    std::size_t altTouched = 0;   ///< 替代朝向下的触及数。
    int altVariants = 0;          ///< 达到该触及数的替代朝向个数；>1 意味着朝向不唯一。
};

/**
 * @brief XY 自动对位的结果（孔↔脚图案刚体平移的全候选搜索结果）。
 */
struct AltiumXYAlign {
    bool valid = false;  ///< 是否所有脚都落进各自的孔、且每个孔都有脚（完全对齐）。
    QPointF delta;  ///< 放置平移（模型 STEP 坐标系，毫米）：0 表示不动当前放置。
    std::size_t legsTotal = 0;  ///< 板面之下识别出的脚柱数。
    std::size_t legsPlaced = 0;  ///< 最终放置下落进孔空腔的脚柱数。
    std::size_t holesTotal = 0;  ///< 钻孔总数。
    std::size_t holesFilled = 0;  ///< 最终放置下有脚穿过的钻孔数。
    std::size_t bestPairs = 0;  ///< 择优候选的匹配对数（平移门之前）：两轮比的是它，
    std::size_t bestTight = 0;  ///< 其中轴心真重合的对数——门被打回后仍代表本轮识别
                                ///< 出的图案质量，否则“被拒的那轮”看起来一无所获。
    QString warning;  ///< 未完全对齐时的逐脚/逐孔说明（含候选平移超 8mm 等）；完全对齐时为空。
};

/**
 * @brief 通孔元件“下降首触”坐面算法（切片 outline 按原始坐标刚体判定进孔空腔）。
 * @details 模型顶点按水平切片分组；元件沿 Z 下降到板面时，切片能通过孔空腔
 *          当且仅当其每个 XY 连通分量的凸包按原始坐标（STEP/放置坐标系，与孔
 *          投影同一坐标系）直接落在某个孔的空腔内——不做质心重定位：不在孔轴
 *          上的宽轮廓（本体底缘环、凸缘、安装耳片）即使形状装得进孔形状也不
 *          算通行，下探即与板面碰撞；脚与孔按同一 origin authored（XY 放置把
 *          网格中心对齐封装原点），脚轴线落在孔轴上；脚弯折只要弯后轮廓仍在
 *          孔空腔内仍通过。板面之下（Z<0）窄碎片的例外分两类。含实心截面的柱
 *          （凸包面积 ≥ 0.2×外接圆）悬垂的唯一通行证是“冲着孔”：柱轴与半径之圆
 *          与某孔空腔相交，且要么延伸 ≥ 板厚（CAP-TH 脚尖离轴 0.70 仍盖到 Ø1.0
 *          孔口），要么轴已在孔空腔内（HR911130A 锁脚、TYPE-C 尾腿、31-M-31 耳片）；
 *          不对孔的实心柱是本体特征（RK09 支撑耳延伸 2.95 却离槽腔边界 0.25），
 *          在自己最低切片触板停住。其余（无实心截面的采样残片）：凸包平移到孔中心
 *          后能装进孔形状的碎片，若属于某根识别出的脚（柱轴在张脚容差内），只有确实
 *          是“穿过板的柱子”时才不阻塞下降——柱有竖向延伸（跨多个切片），或其最低
 *          切片已穿出板的下表面（Z < −板厚）；单层又留在板厚以内的不是柱子，而是
 *          咬在孔周板面上的搭爪/本体水平台阶（G5V-2 角部卡扣只有 z=−0.40 一层），
 *          在自己平面触板停住。不属于任何脚的碎片按整层合起来判：联合凸包面积超过
 *          最大孔空腔面积三倍时这一层根本没有孔能装下它——本体底缘触板（XKB 壳角
 *          在 −2.50 铺开 6×14mm，是最大孔的 4.9 倍）；该联合判定只在板面以下两倍
 *          板厚以内生效，更深处是坐好后悬在板背面的脚端/卡爪（RK09 张开的开关脚尖
 *          在 −10.5mm）；零星一两点的采样（联合面积为 0）
 *          继续放行，本体真正的支承面由更浅处的稠密切片给出。装不进孔的
 *          宽碎片（脚 extension 凸缘的宽弦、球头、安装耳片）一律是碰撞，不参与
 *          该例外——约束下降的是与孔空腔不相容的轮廓（本体、凸缘）。分量分组
 *          阈值几何推导：
 *          不超过孔间最小间距的一半——相邻孔通道必然分离；宽轮廓的网格弦保持
 *          连通，其凸包超出孔空腔即判触板。切片能通过即进入孔空腔不触板；最先
 *          不能通过的切片触板即停，坐面 = 其 Z，再往下坐没有意义。全部切片可
 *          通过（细针模型）或无可解析顶点时 valid=false，由调用方回退贴板规则。
 */
class AltiumStepSeating final {
public:
    /**
     * @brief 解析 STEP 文本中的网格顶点（VERTEX_POINT → CARTESIAN_POINT）。
     * @param stepData STEP 文件内容。
     * @return 顶点列表；超出 outlierLimit 的占位点被忽略。
     */
    static std::vector<AltiumStepPoint> parseStepVertices(const QByteArray& stepData);

    /**
     * @brief 求模型放置的平面投影框架（见 AltiumModelFrame）。
     * @param rotXDeg 绕 X 轴旋转角（度）。
     * @param rotYDeg 绕 Y 轴旋转角（度）。
     * @param rotZDeg 绕 Z 轴旋转角（度）。
     * @return 三轴旋转矩阵 R = Rz·Ry·Rx 的 2×2 左上块；仅当 rotX/rotY 是 180°
     *         的整数倍时该块封闭（不含 Z 分量），其余角度按同一公式投影。
     */
    static AltiumModelFrame modelFrame(double rotXDeg, double rotYDeg, double rotZDeg);

    /**
     * @brief 计算点集的凸包（单调链算法）。
     * @param points 输入点。
     * @return 逆时针凸包顶点；点数 < 3 时返回原列表。
     */
    static std::vector<QPointF> convexHull(const std::vector<QPointF>& points);

    /**
     * @brief 判定点是否在孔形状内（圆/槽/方，按孔旋转角）。
     */
    static bool pointInHole(const QPointF& point, const AltiumSeatingHole& hole);

    /**
     * @brief 判定切片 outline 按原始坐标能否通过孔形状（圆/槽/方，含旋转；刚体，不重定位）。
     * @param outline 切片顶点集（内部取凸包）。
     * @param hole 孔几何。
     */
    static bool outlineFitsHole(const std::vector<QPointF>& outline, const AltiumSeatingHole& hole);

    /**
     * @brief 计算坐面：下降首触（最低不可通过切片）。
     * @param points 模型顶点（STEP 坐标系，毫米）。
     * @param holes 孔（STEP 坐标系投影，毫米）。
     * @return 有效时 seat = 最先触板的切片 Z；无顶点/全部可通过时 valid=false。
     */
    static AltiumSeatingResult computeSeat(const std::vector<AltiumStepPoint>& points,
                                           const std::vector<AltiumSeatingHole>& holes);

    /**
     * @brief SMD 端子自检：模型底面接触带（z ≤ 最低顶点 + 0.05mm）应触及焊盘。
     * @details 接触带是回流焊端子的着板足迹；四个轴向朝向（ΔROTZ = 0/90/180/270）
     *          各算一次触及数，供调用方判断“换一个朝向就对上了”——那是唯一可证伪
     *          的陈述（存储的 ROTZ 与焊盘图案不符，如 IND-SMD_4P-L12.2：八个端子
     *          落在 y=±6.1 棱线上，当前朝向一个盘都不沾）。各朝向都对不上时保持
     *          沉默：底部常常只是壳体塑料缘（SIM 座 82 顶点围成一圈，真触点在
     *          z=+0.24 落在盘上），顶点采样区分不了“缘”与“错位端子”，报出来是噪声。
     *          接触带顶点数少于 max(4, 焊盘数) 时跳过——球栅/切点模型没有可靠的
     *          端子足迹。altVariants 记下达到最优触及数的替代朝向个数：方形图案
     *          下 90° 与 270° 常常并列，此时不存在唯一答案。
     *          结果只用于告警，不改变放置。
     * @param vertices 模型顶点（STEP 坐标系，毫米）。
     * @param frame 模型放置的平面投影框架。
     * @param modelXyMm 模型 XY 平移（毫米，渲染系）。
     * @param pads 焊盘矩形（渲染系，毫米）。
     */
    static AltiumSmdTerminalCheck checkSmdTerminals(const std::vector<AltiumStepPoint>& vertices,
                                                    const AltiumModelFrame& frame,
                                                    const QPointF& modelXyMm,
                                                    const std::vector<AltiumSmdPadRect>& pads);

    /**
     * @brief XY 自动对位：板面之下（Z<0）的脚截面聚成脚柱（实心判定 凸包面积 ≥
     *          0.2×外接圆；稀疏 BREP 的两点弦按直径采样收下——轴心=中点、
     *          半径=半长，半长 <0.05mm（重合顶点，无宽度信息）或超过最大孔半径
     *          （本体长弦）不收；单顶点不收。
     *          质心重叠邻近合并、漂移 ≤0.45mm；代表截面取最靠板面的切片——脚穿过板面
     *          时的截面），对候选平移 δ ∈ {孔 − 脚质心} ∪ {最近孔向量分量中位
     *          数} ∪ {0} 做完全二分匹配（每孔独占一脚；脚落进孔 = 平移后脚轴
     *          落在孔轴上，容差 max(0, 孔半径 − 脚内切半径) + 质心中位数的网格
     *          抖动容差 0.15mm——扁平引脚按宽度穿圆孔；脚比孔宽（过盈）时横向
     *          余量取 0，只有轴心重合才算落进孔：XKB 式 1.0mm 刀形脚穿 Ø0.5 孔
     *          容差本为负，任何平移都算不出覆盖，元件永远留在错位上），选覆盖
     *          最多的方案（同覆盖取最小 |δ|；已对齐时 δ=0 胜出，均匀库不动）。
     *          候选含两套：脚↔孔心（authoring 约定）与脚↔孔轴投影（槽的自由度）；
     *          同 pairs/tight/轴向残差时取**更接近孔心**的平移——槽的轴向自由度
     *          属于 seating（脚可以贴在槽内任何处），不属于放置（模型按孔中心
     *          authored，沿轴滑移会把本体特征拽偏：RJ-064 实测滑 0.65mm 后元件
     *          吊起 1.756mm）。
     *          |δ| < 0.05mm 的候选不进入择优——那是网格噪声在中位数上的残留，
     *          不足以记一次移动。
     *          择优只在“匹配对数不少于最大值−1”的候选中进行，按 轴心真重合对数
     *          (tight) → 对数 → 平均残差 → |δ| 取优：多一对偶然贴合不值 0.19mm 的
     *          整体错位（TYPE-C-24P：δ.y=−3.203 匹配 16 对但 14 根脚挂 0.242mm 残差，
     *          δ.y=−3.438 匹配 15 对而平均 0.050）。
     *          只有把多数“较小图案”落进对方图案、且孔图案过半被填满的平移才移动
     *          放置（≥ ⌈min(脚数,孔数)/2⌉、≥ ⌈孔数/2⌉、且至少 2 对）：脚远多于孔
     *          的元件（电位器/RJ45/IDC）按脚数取多数永远不够，而孔已被填满却是
     *          确凿的错位；只看脚图案会把“脚只是孔图案的子集”误对齐（RJ45
     *          R-RJ45R08P：模型只采到一排 4 针，整排套进两排孔的下排，4/4 脚却只
     *          填 4/10 孔，把本来居中的放置挪开 0.435mm）。全部脚落进孔
     *          （≥2 根）的平移不受 8mm 上限（确凿图案重合，EC11 错位本身
     *          9.7mm），上限只约束部分覆盖的平移（超 8mm 视为数据异常不动）。
     *          valid 要求所有脚进孔、所有孔有脚，且没有过盈配合——轴心对齐但
     *          截面宽于孔的脚如实告警（“cross-section … > hole … (axis aligned,
     *          interference fit)”）；其余未对齐项逐脚（偏轴距离）逐孔（无脚）
     *          列出。
     *
     *          两点弦判据分两轮：先用纯实心判据，再用“实心 + 弦”。择优序为①“本轮
     *          认出的脚有没有全部落进孔”（自证完整）②落进孔的脚数③平移更小者
     *          （同样可信就别多搬）④脚柱数（诊断更实），全平取实心轮。只看脚数会出错：R-RJ45R08P 的弦轮
     *          把变压器安装凸缘也算成脚（32 根），δ=0 时其中 6 根正好压在孔轴上，
     *          “6 > 4”就推翻了实心轮 4/4 全进的确凿对齐（4 个信号孔反而空了）。
     *          弦会把本体卡爪、盘缘弧、凸缘算成脚（EC11 的脚柱数从 3 涨到 14），
     *          无条件采用就永远凑不齐“全部脚进孔”，8mm 上限重新
     *          咬住 EC11 的 9.7mm 错位、把已验收的放置推回原位；反过来 DC 座、XKB、
     *          RJ45、SIM 座的脚在导出网格里塌成两点弦，实心轮认不出（legs=0/0），
     *          元件只能靠基准放置规则——它对三角孔图案是错的。两轮取优既救这些，
     *          又不动那些。
     * @param points 模型顶点（STEP 坐标系，毫米）。
     * @param holes 孔（STEP 坐标系投影，毫米，按当前放置）。
     * @return delta/warning：见上述规则；识别不出脚柱时 legsTotal=0 并告警。
     */
    static AltiumXYAlign computeXYDelta(const std::vector<AltiumStepPoint>& points,
                                        const std::vector<AltiumSeatingHole>& holes);
};

}  // namespace EasyKiConverter
