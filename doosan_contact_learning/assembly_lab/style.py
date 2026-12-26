STYLE = """
QWidget {font-size:13px;color:#213b55;}
QWidget#app {background:#e8eef4;}
QFrame#panel, QScrollArea, QScrollArea > QWidget > QWidget, QTabWidget::pane {
 background:#ffffff; border:0; border-radius:7px;}
QFrame#bar {background:#11253a; border:0;}
QLabel#brand {font-size:19px;font-weight:700;color:#f6f9fc;}
QLabel#engine {font-size:12px;color:#83ddd3;font-weight:600;}
QLabel#heading {font-size:15px;font-weight:700;color:#183550;}
QLabel#metric {font-family:"DejaVu Sans";font-size:26px;font-weight:700;color:#102e48;}
QLabel#section {font-size:14px;font-weight:700;color:#047b76;padding:5px 0 3px 0;}
QLabel#muted {font-size:12px;color:#637c93;}
QLabel#field {color:#405971;}
QLabel#number {font-family:"DejaVu Sans";font-size:13px;font-weight:600;}
QLabel#clock {font-family:"DejaVu Sans Mono";font-size:15px;font-weight:bold;}
QLabel#pair {background:#eff5f9;border-radius:5px;color:#3b566e;padding:8px;}
QLabel#tag {color:#027f76;background:#ddf6ef;border-radius:4px;padding:4px 8px;font-weight:600;}
QLabel#X {color:#d65148;font-weight:bold;}
QLabel#Y {color:#028871;font-weight:bold;}
QLabel#Z {color:#297bc7;font-weight:bold;}
QPushButton,QComboBox,QDoubleSpinBox,QLineEdit {background:#ffffff;border:1px solid #cfdae5;
 border-radius:5px;padding:5px 8px;min-height:17px;selection-background-color:#027f76;}
QDoubleSpinBox {padding:5px 20px 5px 1px;min-height:20px;}
QDoubleSpinBox::up-button,QDoubleSpinBox::down-button {
 subcontrol-origin:border;width:19px;background:#ecf4f8;border:1px solid #cfdfe8;}
QDoubleSpinBox::up-button {subcontrol-position:top right;border-top-right-radius:5px;}
QDoubleSpinBox::down-button {subcontrol-position:bottom right;border-bottom-right-radius:5px;}
QDoubleSpinBox::up-arrow,QDoubleSpinBox::down-arrow {image:none;}
QDoubleSpinBox::up-button:hover,QDoubleSpinBox::down-button:hover {background:#c7ece6;}
QDoubleSpinBox::up-button:pressed,QDoubleSpinBox::down-button:pressed {background:#8bdbcd;}
QDoubleSpinBox:focus,QLineEdit:focus,QComboBox:focus {border:1px solid #099b90;}
QPushButton:hover,QComboBox:hover {background:#f1fbfa;border-color:#3eaaa0;}
QPushButton:pressed {background:#d3f1ea;}
QPushButton:checked {background:#e1f5f1;color:#00796f;border:1px solid #8dd3c9;font-weight:600;}
QPushButton#main {background:#007f77;color:white;border:1px solid #007f77;font-weight:bold;padding:6px 15px;}
QPushButton#main:hover {background:#036d68;}
QPushButton#light {color:#e7f0fa;background:#203950;border:1px solid #314c64;padding:5px 11px;}
QPushButton#light:hover {background:#36536e;}
QPushButton#light:disabled {color:#7991a7;background:#172d42;border:1px solid #293f56;}
QPushButton:disabled,QPushButton#main:disabled {color:#93a7ba;background:#f4f7f9;border-color:#e2e9ef;}
QPushButton::menu-indicator {width:0px;}
QComboBox QAbstractItemView,QMenu {background:white;selection-background-color:#dbf4ee;selection-color:#123e4b;}
QMenu {border:1px solid #cedae5;padding:5px;}
QMenu::item {padding:7px 25px 7px 14px;}
QMenu::item:selected {background:#dff5f0;border-radius:4px;}
QMenu::separator {height:1px;background:#deebf4;margin:4px;}
QListWidget {border:0;outline:none;}
QListWidget::item {border:0;padding:4px;border-radius:5px;}
QListWidget::item:selected {background:#def4ef;color:#02675f;}
QListWidget::item:hover:!selected {background:#f0f5f8;}
QCheckBox {spacing:5px;}
QTabBar::tab {padding:11px 14px;min-width:52px;background:#fff;color:#617890;border-bottom:2px solid #e8eef4;}
QTabBar::tab:selected {font-weight:700;color:#027970;border-bottom:2px solid #008c80;}
QScrollBar:vertical {width:8px;background:#f5f8fb;}
QScrollBar::handle:vertical {background:#cbd7e3;border-radius:4px;min-height:28px;}
QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical {height:0;}
QToolTip {background:#11283c;color:white;padding:5px;border-radius:3px;}
"""
