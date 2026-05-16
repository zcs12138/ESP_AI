#!/bin/bash
# Generate Chinese font for fitness AI coach
# Characters: current set + fitness terms + common AI response words

SYMBOLS="开始训练结束空闲下降底部上升检测深蹲弓步仰卧起坐跳跃体侧屈二头弯举肩推手臂前举次传感器数据腰部手腕横滚俯仰已连接未连接教练就绪"
SYMBOLS="${SYMBOLS}核心收紧注意姿势保持呼吸用力回正左右前后上下慢快停"
SYMBOLS="${SYMBOLS}动作标准幅度到位发力放松膝盖背部臀部肩膀手臂"
SYMBOLS="${SYMBOLS}错误正确很好不错继续加油坚持努力身体站直弯腰挺胸收腹"
SYMBOLS="${SYMBOLS}脚掌着地膝盖脚尖方向不要内扣外翻保持中立稳定平衡"
SYMBOLS="${SYMBOLS}速度均匀控制惯性保护关节避免受伤热身拉伸放松"

echo "Generating font with characters: ${SYMBOLS}"
echo "Character count: $(echo -n "${SYMBOLS}" | wc -m)"

# Run lv_font_conv
lv_font_conv \
    --bpp 2 \
    --size 14 \
    --no-compress \
    --stride 1 \
    --align 1 \
    --font NotoSerifCJKsc-Regular.otf \
    --symbols "${SYMBOLS}" \
    --range 32-126 \
    --format lvgl \
    -o cn_font.c

echo "Font generated: cn_font.c"
