"""Read-only camera and semantic graphics for the native navigation console."""
import math
import time
from collections import deque

from PyQt5 import QtCore, QtGui, QtWidgets as W


COLORS = {'fire': '#ce5236', 'person': '#347db1', 'goods': '#aa792e',
          'drum':'#8871aa','pallet':'#72804b','board':'#8f6953'}
NAMES = {'fire': '火源', 'person': '行人', 'goods': '纸箱',
         'drum':'桶','pallet':'托盘','board':'木板'}


class CameraView(W.QWidget):
    """Keep the latest frame, including its real freshness; never stretch pixels."""
    def __init__(self):
        super().__init__()
        self.setMinimumSize(240, 165)
        self.setSizePolicy(W.QSizePolicy.Expanding, W.QSizePolicy.Expanding)
        self.image = QtGui.QImage()
        self.received = 0.
        self.arrivals = deque(maxlen=30)
        self.error = ''
        self.stamp = None
        self.detections = []

    def accept(self, msg, received, detections=None):
        formats = {'rgb8': (3, QtGui.QImage.Format_RGB888),
                   'bgr8': (3, QtGui.QImage.Format_RGB888),
                   'rgba8': (4, QtGui.QImage.Format_RGBA8888),
                   'bgra8': (4, QtGui.QImage.Format_RGBA8888),
                   'mono8': (1, QtGui.QImage.Format_Grayscale8)}
        try:
            channels, fmt = formats[msg.encoding.lower()]
            if (msg.width <= 0 or msg.height <= 0 or msg.step < msg.width * channels
                    or len(msg.data) < msg.step * msg.height):
                raise ValueError('图像数据不完整')
            image = QtGui.QImage(bytes(msg.data), msg.width, msg.height, msg.step, fmt).copy()
            if msg.encoding.lower() in ('bgr8', 'bgra8'):
                image = image.rgbSwapped()
            self.image = image
            self.received = received
            self.arrivals.append(received)
            self.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.detections = detections or []
            self.error = ''
        except (KeyError, ValueError, TypeError) as exc:
            self.error = '画面解码失败：' + str(exc)
        self.update()

    def reset(self):
        self.image = QtGui.QImage()
        self.received = 0.
        self.arrivals.clear()
        self.stamp = None
        self.detections = []
        self.update()

    def paintEvent(self, event):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(), QtGui.QColor('#1c2329'))
        stale = time.monotonic() - self.received > 1.5
        if not self.image.isNull():
            size = self.image.size().scaled(self.size(), QtCore.Qt.KeepAspectRatio)
            rect = QtCore.QRect(QtCore.QPoint((self.width()-size.width())//2,
                                             (self.height()-size.height())//2), size)
            p.drawImage(rect, self.image)
            if not stale:
                p.save()
                p.setClipRect(rect)
                sx, sy = rect.width()/self.image.width(), rect.height()/self.image.height()
                p.setFont(QtGui.QFont('Noto Sans CJK SC', 9, QtGui.QFont.Bold))
                metrics = p.fontMetrics()
                label_rects = []
                for detection in self.detections:
                    try:
                        label = detection['label']
                        x,y,w,h = (float(v) for v in detection['bbox_xywh'])
                        score = float(detection['score'])
                        if label not in NAMES or not all(math.isfinite(v) for v in (x,y,w,h,score)) or w<=0 or h<=0:
                            continue
                        box = QtCore.QRectF(rect.x()+x*sx,rect.y()+y*sy,w*sx,h*sy).intersected(QtCore.QRectF(rect))
                        if box.isEmpty():continue
                        p.setPen(QtGui.QPen(QtGui.QColor('#00ee62'), 2))
                        p.setBrush(QtCore.Qt.NoBrush);p.drawRect(box)
                        text = f'{NAMES[label]} {score:.2f}'
                        width = min(float(rect.width()),float(metrics.horizontalAdvance(text)+8))
                        height = float(metrics.height()+2)
                        left = max(float(rect.left()),min(box.left(),rect.right()-width+1))
                        candidates=[box.top()-height,box.bottom()+1,box.top()]
                        candidates += [rect.top()+i*height for i in range(max(1,int(rect.height()/height)))]
                        label_rect=None
                        for top in candidates:
                            candidate=QtCore.QRectF(left,top,width,height)
                            if candidate.top()>=rect.top() and candidate.bottom()<=rect.bottom()+1 and not any(candidate.intersects(other) for other in label_rects):
                                label_rect=candidate;break
                        if label_rect is None:
                            label_rect=QtCore.QRectF(left,max(float(rect.top()),min(box.top(),rect.bottom()-height+1)),width,height)
                        label_rects.append(label_rect)
                        p.fillRect(label_rect,QtGui.QColor(0,120,45,220))
                        p.setPen(QtGui.QColor('white'))
                        p.drawText(label_rect.adjusted(4,0,-2,0),QtCore.Qt.AlignVCenter,text)
                    except (KeyError,ValueError,TypeError,OverflowError):
                        continue
                p.restore()
            if stale:
                p.fillRect(self.rect(), QtGui.QColor(16, 23, 29, 150))
        if self.image.isNull() or stale or self.error:
            p.setPen(QtGui.QColor('#bfc9d0'))
            text = self.error or ('等待前视相机画面' if self.image.isNull() else '画面已暂停 · 保留最后一帧')
            p.drawText(self.rect().adjusted(12, 25, -12, -12), QtCore.Qt.AlignCenter, text)
        fps = ((len(self.arrivals)-1)/(self.arrivals[-1]-self.arrivals[0])
               if len(self.arrivals)>1 and self.arrivals[-1]>self.arrivals[0] else 0.)
        status = '等待连接' if self.image.isNull() else ('画面过期' if stale else f'实时  {fps:.1f} Hz')
        p.fillRect(QtCore.QRect(0, 0, self.width(), 28), QtGui.QColor(17, 24, 30, 210))
        p.setPen(QtGui.QColor('#e1e7eb'))
        p.drawText(QtCore.QRect(12, 0, self.width()-24, 28), QtCore.Qt.AlignVCenter,
                   '前视相机  /  '+status)


class SemanticPin(W.QGraphicsItem):
    """Constant-size vector pictograms stay legible at any map zoom."""
    def __init__(self, kind, text, retained=False):
        super().__init__()
        self.kind, self.text, self.retained = kind, text, retained
        self.label_offset = QtCore.QPointF(16, -11)
        self.setFlag(W.QGraphicsItem.ItemIgnoresTransformations)
        self.setZValue(12)

    def boundingRect(self):
        return QtCore.QRectF(-13, -15, 26, 30).united(self.label_rect()).adjusted(-1,-1,1,1)

    def label_rect(self):
        return QtCore.QRectF(self.label_offset, QtCore.QSizeF(80, 22))

    def set_label_offset(self, x, y):
        self.prepareGeometryChange()
        self.label_offset = QtCore.QPointF(x, y)
        self.update()

    def paint(self, p, option, widget=None):
        color = QtGui.QColor(COLORS[self.kind])
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.setPen(QtGui.QPen(QtGui.QColor('#ffffff'), 1.5))
        p.setBrush(color)
        p.drawEllipse(QtCore.QRectF(-12, -12, 24, 24))
        p.setPen(QtGui.QPen(QtGui.QColor('white'), 1.5))
        p.setBrush(QtCore.Qt.NoBrush)
        if self.kind == 'person':
            p.drawEllipse(QtCore.QRectF(-2.4, -7.5, 4.8, 4.8))
            p.drawLine(QtCore.QPointF(0, -2), QtCore.QPointF(0, 3))
            for x, y in [(-5, 0), (5, 0), (-4, 8), (4, 8)]:
                p.drawLine(QtCore.QPointF(0, 1), QtCore.QPointF(x, y))
        elif self.kind == 'drum':
            p.drawRoundedRect(QtCore.QRectF(-6,-6,12,13),2,2)
            p.drawLine(QtCore.QPointF(-6,-2),QtCore.QPointF(6,-2))
            p.drawLine(QtCore.QPointF(-6,3),QtCore.QPointF(6,3))
        elif self.kind == 'board':
            p.drawPolygon(QtGui.QPolygonF([QtCore.QPointF(-7,3),QtCore.QPointF(4,-7),QtCore.QPointF(8,-3),QtCore.QPointF(-3,7)]))
        elif self.kind == 'pallet':
            for y in (-5,0,5):p.drawLine(QtCore.QPointF(-7,y),QtCore.QPointF(7,y))
            for x in (-5,5):p.drawLine(QtCore.QPointF(x,-5),QtCore.QPointF(x,7))
        elif self.kind == 'goods':
            p.drawRect(QtCore.QRectF(-6, -5, 12, 11))
            p.drawLine(QtCore.QPointF(-6, -1), QtCore.QPointF(6, -1))
            p.drawLine(QtCore.QPointF(0, -5), QtCore.QPointF(0, 2))
        else:
            path = QtGui.QPainterPath(QtCore.QPointF(0, -8))
            path.cubicTo(8, 0, 7, 8, 0, 8)
            path.cubicTo(-8, 8, -7, 1, -3, -2)
            path.cubicTo(-3, 2, 2, 1, 0, -8)
            p.drawPath(path)
        rect = self.label_rect()
        if self.label_offset != QtCore.QPointF(16, -11):
            p.setPen(QtGui.QPen(color, .8))
            p.drawLine(QtCore.QPointF(0, 0), rect.center())
        p.setPen(QtCore.Qt.NoPen)
        p.setBrush(QtGui.QColor(255, 255, 255, 235))
        p.drawRoundedRect(rect, 3, 3)
        p.setPen(color)
        p.setFont(QtGui.QFont('Noto Sans CJK SC', 8))
        p.drawText(rect.adjusted(4,0,-2,0), QtCore.Qt.AlignVCenter, self.text)


class RegionLabel(W.QGraphicsItem):
    def __init__(self, text):
        super().__init__()
        self.setFlag(W.QGraphicsItem.ItemIgnoresTransformations)
        self.setToolTip(text)
        self.font = QtGui.QFont('Noto Sans CJK SC', 8)
        metrics = QtGui.QFontMetrics(self.font)
        self.text = metrics.elidedText(text, QtCore.Qt.ElideRight, 104)
        self.width = metrics.horizontalAdvance(self.text)+8

    def boundingRect(self):
        return QtCore.QRectF(-self.width/2, -9, self.width, 18)

    def paint(self, p, option, widget=None):
        p.setFont(self.font)
        p.fillRect(self.boundingRect(), QtGui.QColor(249, 251, 251, 210))
        p.setPen(QtGui.QColor('#72838b'))
        p.drawText(self.boundingRect(), QtCore.Qt.AlignCenter, self.text)


def polygon_item(points, color, width=.025):
    polygon = QtGui.QPolygonF([QtCore.QPointF(float(x), -float(y)) for x, y in points])
    item = W.QGraphicsPolygonItem(polygon)
    item.setPen(QtGui.QPen(QtGui.QColor(color), width))
    fill = QtGui.QColor(color)
    fill.setAlpha(22)
    item.setBrush(fill)
    return item


def interior_label(polygon):
    """Find an interior label point even in concave factory regions."""
    bounds = polygon.boundingRect()
    center = bounds.center()
    if polygon.containsPoint(center, QtCore.Qt.OddEvenFill):
        return center
    candidates = [QtCore.QPointF(bounds.left()+bounds.width()*x/10,
                                bounds.top()+bounds.height()*y/10)
                  for x in range(1, 10) for y in range(1, 10)]
    inside = [p for p in candidates if polygon.containsPoint(p, QtCore.Qt.OddEvenFill)]
    return min(inside, key=lambda p: (p.x()-center.x())**2+(p.y()-center.y())**2) if inside else polygon[0]


def build_console_ui(ui, map_class):
    ui.setStyleSheet('''
    QWidget {color:#26343e;font-family:"Noto Sans CJK SC","DejaVu Sans";font-size:12px;}
    QMainWindow, QWidget#workspace {background:#eef1f3;}
    QFrame#panel {background:#ffffff;border:1px solid #d9e0e5;border-radius:5px;}
    QFrame#masthead {background:#202c35;border:0;}
    QFrame#masthead QLabel {color:#edf2f5;}
    QLabel#title {font-size:21px;font-weight:600;}
    QLabel#sectionTitle {font-size:14px;font-weight:600;}
    QLabel#muted {color:#73828d;font-size:11px;}
    QPushButton {background:#ffffff;border:1px solid #cfd8df;border-radius:3px;padding:6px 10px;min-height:19px;}
    QPushButton:hover {background:#eaf0f5;border-color:#9baebb;}
    QPushButton:pressed {background:#dce7ef;}
    QPushButton:disabled {color:#a3adb5;background:#f3f5f6;border-color:#e0e5e8;}
    QPushButton#primary {background:#2d6589;color:white;border-color:#2d6589;font-weight:600;}
    QPushButton#primary:hover {background:#245474;}
    QPushButton#primary:disabled {background:#b6c7d3;border-color:#b6c7d3;}
    QPushButton#emergency {background:#f9ece8;color:#a43a2d;border-color:#deb4aa;font-weight:600;}
    QLineEdit,QDoubleSpinBox,QComboBox {background:#fff;border:1px solid #ced8df;border-radius:3px;padding:5px;min-height:18px;selection-background-color:#dce8f1;}
    QLineEdit:focus,QDoubleSpinBox:focus,QComboBox:focus {border-color:#467f9e;}
    QComboBox::drop-down {border:0;width:22px;}
    QTableWidget {background:#fff;alternate-background-color:#f7f9fa;border:1px solid #e2e7eb;gridline-color:#edf0f2;selection-background-color:#e0ebf3;selection-color:#244b67;}
    QHeaderView::section {background:#f4f6f8;border:0;border-bottom:1px solid #dce3e8;color:#6b7d89;padding:7px;font-size:11px;}
    QTableWidget::item {padding:5px;}
    QTextEdit {background:#fff;border:0;color:#647581;font-size:11px;}
    QTabWidget::pane {border:0;border-top:1px solid #e1e6ea;}
    QTabBar::tab {background:transparent;padding:7px 12px;color:#788792;border-bottom:2px solid transparent;}
    QTabBar::tab:selected {color:#2d6589;border-bottom:2px solid #2d6589;}
    QSplitter::handle {background:transparent;}
    QToolButton {border:0;color:#6a7e8d;padding:4px;}
    QCheckBox {spacing:5px;}
    QScrollBar:vertical {background:#f1f4f6;width:8px;} QScrollBar::handle:vertical {background:#c6d1d9;min-height:24px;border-radius:4px;}
    QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical {height:0;}
    QToolTip {background:#24333e;color:white;border:0;padding:6px;}
    ''')
    root = W.QWidget(); root.setObjectName('workspace'); ui.setCentralWidget(root)
    layout = W.QVBoxLayout(root); layout.setContentsMargins(0, 0, 0, 0); layout.setSpacing(0)
    mast = W.QFrame(); mast.setObjectName('masthead')
    header = W.QHBoxLayout(mast); header.setContentsMargins(24, 16, 24, 16)
    title = W.QLabel('巡检工作站'); title.setObjectName('title'); header.addWidget(title)
    sub = W.QLabel('机器人导航与现场监测'); sub.setStyleSheet('color:#a9bbc7;padding-left:14px;'); header.addWidget(sub)
    header.addStretch(); ui.connected = W.QLabel('●  客户端未连接'); header.addWidget(ui.connected)
    layout.addWidget(mast)
    status = W.QHBoxLayout(); status.setContentsMargins(24, 12, 24, 12)
    ui.state_label = W.QLabel('任务状态：等待连接'); ui.state_label.setStyleSheet('font-weight:600;')
    ui.pose_label = W.QLabel('车体坐标：—'); ui.spin_label = W.QLabel('受击自旋：—')
    status.addWidget(ui.state_label, 1); status.addWidget(ui.pose_label); status.addSpacing(30); status.addWidget(ui.spin_label)
    layout.addLayout(status)
    split = W.QSplitter(); split.setHandleWidth(12)
    layout.addWidget(split, 1); layout.setContentsMargins(0, 0, 0, 12)
    def panel():
        frame = W.QFrame(); frame.setObjectName('panel')
        box = W.QVBoxLayout(frame); box.setContentsMargins(14, 12, 14, 12); box.setSpacing(10)
        return frame, box
    def heading(box, title, subtitle=None):
        label = W.QLabel(title); label.setObjectName('sectionTitle'); box.addWidget(label)
        if subtitle:
            label = W.QLabel(subtitle); label.setObjectName('muted'); box.addWidget(label)
    rail = W.QWidget(); rail.setMinimumWidth(330); rail.setMaximumWidth(460)
    left = W.QVBoxLayout(rail); left.setContentsMargins(16, 0, 0, 0); left.setSpacing(12)
    config, formbox = panel(); heading(formbox, '任务设置')
    ui.mode = W.QComboBox()
    for label, value in [('多点导航 · 按列表执行','test'),('厂房事件巡检 · 按区域','factory_patrol'),('正式决策 · 补给 / 占领','formal'),('手动导航 · 单个目标','manual'),('自动探索 · 无先验地图','explore'),('探索到目标 · 逐段建图前往','explore_goal')]:
        ui.mode.addItem(label, value)
    formbox.addWidget(ui.mode)
    ui.patrol_region_row=W.QWidget();region_row=W.QHBoxLayout(ui.patrol_region_row);region_row.setContentsMargins(0,0,0,0)
    ui.region_picker=W.QComboBox();region_row.addWidget(ui.region_picker,1)
    region_add=W.QPushButton('添加区域');region_add.clicked.connect(lambda:ui.factory.add_region());region_row.addWidget(region_add)
    ui.patrol_region_row.hide();formbox.addWidget(ui.patrol_region_row)
    row = W.QHBoxLayout(); ui.file = W.QLineEdit(); ui.file.setPlaceholderText('选择目标配置文件'); ui.file.setToolTip('当前目标配置文件')
    row.addWidget(ui.file); button = W.QPushButton('打开'); button.clicked.connect(ui.open_file); row.addWidget(button); formbox.addLayout(row)
    advanced = W.QToolButton(); advanced.setText('执行参数'); advanced.setCheckable(True); advanced.setToolButtonStyle(QtCore.Qt.ToolButtonTextBesideIcon); advanced.setArrowType(QtCore.Qt.RightArrow); formbox.addWidget(advanced)
    parameters = W.QWidget(); form = W.QFormLayout(parameters); form.setContentsMargins(0, 0, 0, 0)
    ui.loop = W.QCheckBox('循环执行'); ui.loop.setChecked(True)
    ui.wait = W.QDoubleSpinBox(); ui.wait.setRange(0, 3600); ui.wait.setValue(1); ui.wait.setSuffix(' 秒')
    ui.health = W.QDoubleSpinBox(); ui.health.setRange(.01, 1); ui.health.setSingleStep(.05); ui.health.setValue(.25)
    form.addRow(ui.loop); form.addRow('到点停留', ui.wait); form.addRow('补给血量阈值', ui.health)
    parameters.hide(); formbox.addWidget(parameters)
    advanced.toggled.connect(parameters.setVisible)
    advanced.toggled.connect(lambda checked: advanced.setArrowType(QtCore.Qt.DownArrow if checked else QtCore.Qt.RightArrow))
    left.addWidget(config)
    route, box = panel(); heading(box, '目标列表', '双击地图填写选中行坐标，点击开始执行')
    ui.table = W.QTableWidget(0, 4); ui.table.setMinimumHeight(140); ui.table.setHorizontalHeaderLabels(['点名', 'X / m', 'Y / m', 'Z / m'])
    ui.table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch); ui.table.verticalHeader().hide(); ui.table.setAlternatingRowColors(True)
    ui.table.setSelectionBehavior(W.QAbstractItemView.SelectRows); ui.table.setSelectionMode(W.QAbstractItemView.SingleSelection); ui.table.setShowGrid(False); box.addWidget(ui.table, 1)
    row = W.QHBoxLayout(); row.setSpacing(5)
    for title, callback in [('添加', ui.add_point), ('删除', ui.remove_point), ('↑', lambda: ui.move_point(-1)), ('↓', lambda: ui.move_point(1)), ('保存', ui.save_file)]:
        button = W.QPushButton(title); button.clicked.connect(callback); row.addWidget(button)
    box.addLayout(row); left.addWidget(route, 1)
    control, box = panel()
    ui.apply = W.QPushButton('应用配置'); ui.apply.setToolTip('应用并暂停任务，不自动开始运动'); ui.apply.clicked.connect(ui.apply_config); box.addWidget(ui.apply)
    actions = W.QGridLayout(); actions.setSpacing(8)
    ui.start = W.QPushButton('开始 / 继续'); ui.start.setObjectName('primary'); ui.start.clicked.connect(lambda: ui.control('start')); actions.addWidget(ui.start, 0, 0)
    ui.pause = W.QPushButton('暂停'); ui.pause.clicked.connect(lambda: ui.control('pause')); actions.addWidget(ui.pause, 0, 1)
    ui.stop = W.QPushButton('取消任务'); ui.stop.clicked.connect(lambda: ui.control('stop')); actions.addWidget(ui.stop, 1, 0)
    release = W.QPushButton('解除急停'); release.clicked.connect(lambda: ui.set_emergency(False)); actions.addWidget(release, 1, 1)
    emergency = W.QPushButton('急停'); emergency.setObjectName('emergency'); emergency.setToolTip('发布急停，停止平移与自旋'); emergency.clicked.connect(lambda: ui.set_emergency(True)); actions.addWidget(emergency, 2, 0, 1, 2)
    box.addLayout(actions); left.addWidget(control); split.addWidget(rail)
    workspace = W.QWidget(); right = W.QVBoxLayout(workspace); right.setContentsMargins(0, 0, 16, 0); right.setSpacing(12)
    vertical = W.QSplitter(QtCore.Qt.Vertical); vertical.setHandleWidth(12); right.addWidget(vertical)
    map_panel, box = panel(); row = W.QHBoxLayout()
    label = W.QLabel('现场地图'); label.setObjectName('sectionTitle'); row.addWidget(label); row.addStretch()
    ui.map_view = map_class(); ui.map_view.selected.connect(ui.map_selected)
    for title, key in [('分区', 'regions'), ('目标', 'entities'), ('路径', 'path'),('覆盖','coverage')]:
        toggle = W.QCheckBox(title); toggle.setChecked(True); toggle.toggled.connect(lambda checked, k=key: ui.map_view.set_layer(k, checked)); row.addWidget(toggle)
    for title, callback in [('−', lambda: ui.map_view.scale(1/1.25, 1/1.25)), ('+', lambda: ui.map_view.scale(1.25, 1.25)), ('全图', ui.map_view.fit_map)]:
        button = W.QPushButton(title); button.clicked.connect(callback); row.addWidget(button)
    box.addLayout(row); box.addWidget(ui.map_view, 1)
    row = W.QHBoxLayout(); ui.semantic_label = W.QLabel('语义：等待 MTS 数据'); ui.semantic_label.setObjectName('muted'); row.addWidget(ui.semantic_label, 1)
    legend = W.QLabel('  '.join(f'<span style="color:{COLORS[k]}">● {NAMES[k]}</span>' for k in NAMES)); legend.setStyleSheet('font-size:11px;'); row.addWidget(legend); box.addLayout(row)
    ui.target_label = W.QLabel('当前目标：—'); ui.target_label.setWordWrap(True); box.addWidget(ui.target_label)
    ui.explore_label = W.QLabel(''); ui.explore_label.setWordWrap(True); box.addWidget(ui.explore_label)
    vertical.addWidget(map_panel)
    lower = W.QSplitter(); lower.setHandleWidth(12)
    camera_panel, box = panel(); heading(box, '现场影像', '绿色框为图像检测结果；地图目标还需通过深度与定位校验'); ui.camera_view = CameraView(); box.addWidget(ui.camera_view, 1); lower.addWidget(camera_panel)
    info_panel, box = panel(); tabs = W.QTabWidget()
    ui.objects = W.QTableWidget(0, 3); ui.objects.setHorizontalHeaderLabels(['目标', '位置 / m', '观测状态']); ui.objects.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
    ui.objects.verticalHeader().hide(); ui.objects.setShowGrid(False); ui.objects.setAlternatingRowColors(True); ui.objects.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
    ui.objects.setMinimumWidth(290); tabs.addTab(ui.objects, '语义目标')
    ui.log = W.QTextEdit(); ui.log.setReadOnly(True); ui.log.document().setMaximumBlockCount(500); tabs.addTab(ui.log, '运行记录')
    incidents=W.QWidget();incident_box=W.QVBoxLayout(incidents);incident_box.setContentsMargins(0,6,0,0)
    ui.incidents=W.QTableWidget(0,3);ui.incidents.setHorizontalHeaderLabels(['时间','事件','区域 / 位置']);ui.incidents.verticalHeader().hide()
    ui.incidents.setEditTriggers(W.QAbstractItemView.NoEditTriggers);ui.incidents.horizontalHeader().setSectionResizeMode(2,W.QHeaderView.Stretch)
    ui.incidents.setColumnWidth(0,72);ui.incidents.setColumnWidth(1,80);incident_box.addWidget(ui.incidents)
    export=W.QPushButton('导出报告');export.clicked.connect(lambda:ui.factory.export_reports());incident_box.addWidget(export);tabs.addTab(incidents,'事件报告')
    agent=W.QWidget();agent_box=W.QVBoxLayout(agent);agent_box.setContentsMargins(0,6,0,0)
    ui.agent_instruction=W.QLineEdit();ui.agent_instruction.setPlaceholderText('例如：先巡检北侧主通道，再巡检货架存储区');agent_box.addWidget(ui.agent_instruction)
    agent_row=W.QHBoxLayout();ui.agent_propose=W.QPushButton('生成计划');ui.agent_propose.clicked.connect(lambda:ui.factory.propose());agent_row.addWidget(ui.agent_propose)
    ui.agent_confirm=W.QPushButton('确认计划并巡检');ui.agent_confirm.setEnabled(False);ui.agent_confirm.clicked.connect(lambda:ui.factory.confirm_plan());agent_row.addWidget(ui.agent_confirm)
    agent_cancel=W.QPushButton('取消');agent_cancel.clicked.connect(lambda:ui.factory.cancel_agent());agent_row.addWidget(agent_cancel);agent_box.addLayout(agent_row)
    ui.agent_plan=W.QTextEdit();ui.agent_plan.setReadOnly(True);ui.agent_plan.setPlainText('生成计划后，请检查区域列表，再确认执行。');agent_box.addWidget(ui.agent_plan,1)
    ui.agent_instruction.textChanged.connect(lambda _:ui.agent_confirm.setEnabled(False));tabs.addTab(agent,'任务规划');box.addWidget(tabs)
    ui.coverage_table=W.QTableWidget(0,4);ui.coverage_table.setHorizontalHeaderLabels(['区域','覆盖','观察点','状态 / 遗漏原因'])
    ui.coverage_table.setEditTriggers(W.QAbstractItemView.NoEditTriggers);ui.coverage_table.verticalHeader().hide()
    ui.coverage_table.horizontalHeader().setSectionResizeMode(3,W.QHeaderView.Stretch)
    for col,width in ((0,120),(1,90),(2,65)):ui.coverage_table.setColumnWidth(col,width)
    tabs.addTab(ui.coverage_table,'巡检覆盖')
    ui.entrance_table=W.QTableWidget(0,3);ui.entrance_table.setHorizontalHeaderLabels(['入口','观测状态','证据'])
    ui.entrance_table.setEditTriggers(W.QAbstractItemView.NoEditTriggers);ui.entrance_table.verticalHeader().hide()
    ui.entrance_table.horizontalHeader().setSectionResizeMode(W.QHeaderView.Stretch)
    tabs.addTab(ui.entrance_table,'入口状态')
    label = W.QLabel('物品记录经深度复查清除；火源需确认解除。'); label.setObjectName('muted'); box.addWidget(label)
    lower.addWidget(info_panel); lower.setSizes([470, 400]); vertical.addWidget(lower); vertical.setSizes([560, 300]); split.addWidget(workspace); split.setSizes([365, 1060])
    ui.mode.currentIndexChanged.connect(ui.changed); ui.table.itemChanged.connect(ui.changed)
    ui.table.itemSelectionChanged.connect(lambda: ui.changed() if ui.mode.currentData() == 'manual' else None)
    ui.loop.toggled.connect(ui.changed); ui.wait.valueChanged.connect(ui.changed); ui.health.valueChanged.connect(ui.changed)
    ui.note('开始会应用当前目标并执行；应用配置会暂停任务。双击地图只修改草稿。')
