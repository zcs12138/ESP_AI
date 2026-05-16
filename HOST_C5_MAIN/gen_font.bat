@echo off
chcp 65001 >nul
echo Generating Chinese font for fitness AI coach...

npx lv_font_conv --bpp 2 --size 14 --no-compress --stride 1 --align 1 --font NotoSerifCJKsc-Regular.otf --symbols "开始训练结束空闲下降底部上升检测深蹲弓步仰卧起坐跳跃体侧屈二头弯举肩推手臂前举次传感器数据腰部手腕横滚俯仰已连接未连接教练就绪核心收紧注意姿势保持呼吸用力回正左右前后上下慢快停动作标准幅度到位发力放松膝盖背部臀部肩膀手臂错误正确很好不错继续加油坚持努力身体站直弯腰挺胸收腹脚掌着地脚尖方向不要内扣外翻保持中立稳定平衡速度均匀控制惯性保护关节避免受伤热身拉伸的了很太更最也就不对能做再试看看把脚腿背胸头颈脖子腰腹屁股脚踝肘腕站坐蹲推拉抬弯伸扭转向配合节奏幅度重心稳定支撑落地发力感坚持住加油吧哦呀啦嗯，。！？、；：""''【】（）—…·" --range 32-126 --format lvgl -o cn_font.c

echo Done! Font saved as cn_font.c
pause
