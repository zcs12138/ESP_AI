# Generate Chinese font for fitness AI coach
# Characters: current set + fitness terms + common AI response words

$symbols = "开始训练结束空闲下降底部上升检测深蹲弓步仰卧起坐跳跃体侧屈二头弯举肩推手臂前举次传感器数据腰部手腕横滚俯仰已连接未连接教练就绪"
$symbols += "核心收紧注意姿势保持呼吸用力回正左右前后上下慢快停"
$symbols += "动作标准幅度到位发力放松膝盖背部臀部肩膀手臂"
$symbols += "错误正确很好不错继续加油坚持努力身体站直弯腰挺胸收腹"
$symbols += "脚掌着地膝盖脚尖方向不要内扣外翻保持中立稳定平衡"
$symbols += "速度均匀控制惯性保护关节避免受伤热身拉伸放松"

Write-Host "Generating font with characters: $symbols"
Write-Host "Character count: $($symbols.Length)"

# Run lv_font_conv via npx
npx lv_font_conv `
    --bpp 2 `
    --size 14 `
    --no-compress `
    --stride 1 `
    --align 1 `
    --font NotoSerifCJKsc-Regular.otf `
    --symbols $symbols `
    --range 32-126 `
    --format lvgl `
    -o cn_font.c

Write-Host "Font generated: cn_font.c"
