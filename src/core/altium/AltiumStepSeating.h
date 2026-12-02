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
 * @brief XY 自动对位的结果（孔↔脚图案刚体平移的全候选搜索结果）。
 */
struct AltiumXYAlign {
    bool valid = false;  ///< 是否所有脚都落进各自的孔、且每个孔都有脚（完全对齐）。
    QPointF delta;  ///< 放置平移（模型 STEP 坐标系，毫米）：0 表示不动当前放置。
    std::size_t legsTotal = 0;  ///< 板面之下识别出的脚柱数。
    std::size_t legsPlaced = 0;  ///< 最终放置下落进孔空腔的脚柱数。
    std::size_t holesTotal = 0;  ///< 钻孔总数。
    std::size_t holesFilled = 0;  ///< 最终放置下有脚穿过的钻孔数。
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
 *          孔空腔内仍通过。例外：凸包平移到孔中心后能装进孔空腔的碎片（细
 *          脚、脚尖点——脚图案与孔图案对齐即可穿孔）位于板面之下（Z<0）时
 *          不阻塞下降——它们悬在板背面侧，不触板面；装不进孔的碎片（脚
 *          extension 凸缘的宽弦、安装耳片）在其平面触板停住——约束下降的是
 *          与孔空腔不相容的轮廓（本体、凸缘）。分量分组阈值几何推导：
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
     * @brief XY 自动对位：板面之下（Z<0）的实心可穿孔截面聚成脚柱（质心重叠
     *          邻近合并、漂移 ≤0.45mm；代表截面取最靠板面的切片——脚穿过板面
     *          时的截面），对候选平移 δ ∈ {孔 − 脚质心} ∪ {最近孔向量分量中位
     *          数} ∪ {0} 做完全二分匹配
     *          （每孔独占一脚；脚落进孔 = 平移后脚轴落在孔轴上，容差 孔半径 −
     *          脚内切半径 + 质心中位数的网格抖动容差 0.15mm——扁平引脚按宽度穿
     *          圆孔，脚比孔宽出 ≤容差仍算落进孔并如实告警，远超孔的脚不算），
     *          选覆盖最多脚的方案（同覆盖取最小 |δ|；已对齐时 δ=0 胜出，均匀库
     *          不动）。只有把多数脚落进孔的平移才移动放置（≥ ⌈脚数/2⌉ 且至少
     *          2 根——少数脚重合是巧合/图案不匹配，单根宽板碰巧压孔也不动）；
     *          全部脚落进孔的平移不受 8mm 上限（确凿图案重合，EC11 错位本身
     *          9.7mm），上限只约束部分覆盖的平移（超 8mm 视为数据异常不动）。
     *          完全对齐（所有脚进孔且所有孔有脚）时 valid=true、warning 为空；否则 warning 逐脚（截面比孔宽/
     *          偏轴距离）逐孔（无脚）列出未对齐项。
     * @param points 模型顶点（STEP 坐标系，毫米）。
     * @param holes 孔（STEP 坐标系投影，毫米，按当前放置）。
     * @return delta/warning：见上述规则；识别不出脚柱时 legsTotal=0 并告警。
     */
    static AltiumXYAlign computeXYDelta(const std::vector<AltiumStepPoint>& points,
                                        const std::vector<AltiumSeatingHole>& holes);
};

}  // namespace EasyKiConverter
