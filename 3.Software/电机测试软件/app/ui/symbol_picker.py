"""Select scalar fields by their full C path. The preview uses sample symbols."""
from PySide6 import QtWidgets as W
from PySide6.QtCore import Qt, QEvent, QSignalBlocker
from PySide6.QtGui import QColor

from .traces import COLORS


class FieldDelegate(W.QStyledItemDelegate):
    """Use one toggle for the whole field row, including the check indicator."""
    def paint(self, painter, option, index):
        super().paint(painter, option, index)
        if index.column() or not index.data(Qt.UserRole):
            return
        opt = W.QStyleOptionViewItem(option)
        self.initStyleOption(opt, index)
        rect = opt.widget.style().subElementRect(W.QStyle.SE_ItemViewItemCheckIndicator,
                                               opt, opt.widget)
        painter.save()
        painter.setPen(opt.palette.text().color() if opt.checkState == Qt.Checked
                       else QColor("#597088"))
        painter.drawRoundedRect(rect.adjusted(0, 0, -1, -1), 2, 2)
        painter.restore()

    def editorEvent(self, event, model, option, index):
        name = index.siblingAtColumn(0)
        if event.type() in (QEvent.MouseButtonPress, QEvent.MouseButtonRelease,
                            QEvent.MouseButtonDblClick) and event.button() == Qt.LeftButton:
            if name.data(Qt.UserRole):
                if event.type() == QEvent.MouseButtonRelease:
                    checked = name.data(Qt.CheckStateRole) == Qt.Checked.value
                    model.setData(name, Qt.Unchecked.value if checked else Qt.Checked.value,
                                  Qt.CheckStateRole)
                return True
        return super().editorEvent(event, model, option, index)


class SymbolPicker(W.QDialog):
    def __init__(self, parent, symbols, selected):
        super().__init__(parent)
        self.setWindowTitle("参数选择")
        self.resize(540, 510)
        self.setStyleSheet("""
        QDialog {background:#11161e;}
        QLineEdit {padding:7px;background:#151e28;border:1px solid #394858;border-radius:4px;}
        QTreeWidget {background:#11161e;color:white;border:0;outline:none;}
        QTreeWidget::item {height:31px;border:0;}
        QTreeWidget::item:hover {background:#1b2a34;}
        QHeaderView::section {background:#1a2330;color:#a8b9cc;padding:7px;border:0;}
        QPushButton#accept, QPushButton:checked {color:#a1e6e1;background:#1b3037;border-color:#386061;}
        QHeaderView {background:#1a2330;}
        QScrollBar:vertical {background:#11161e;width:8px;}
        QScrollBar::handle:vertical {background:#394858;min-height:24px;border-radius:4px;}
        QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical {height:0;}
        QScrollBar::add-page:vertical,QScrollBar::sub-page:vertical {background:none;}
        """)
        root = W.QVBoxLayout(self)
        root.setContentsMargins(16,16,16,16)
        root.setSpacing(10)
        top = W.QHBoxLayout()
        self.query = W.QLineEdit(placeholderText="搜索参数名称或路径")
        self.query.setClearButtonEnabled(True)
        self.only = W.QPushButton("只看已选", checkable=True, autoDefault=False)
        top.addWidget(self.query,1)
        top.addWidget(self.only)
        root.addLayout(top)

        self.tree = t = W.QTreeWidget()
        t.setHeaderLabels(["参数名称","类型"])
        t.header().setStretchLastSection(False)
        t.header().setSectionResizeMode(0, W.QHeaderView.Stretch)
        t.headerItem().setTextAlignment(1, Qt.AlignCenter)
        t.setColumnWidth(1, 104)
        t.setIndentation(20)
        t.setUniformRowHeights(True)
        t.setExpandsOnDoubleClick(False)
        t.setSelectionMode(W.QAbstractItemView.NoSelection)
        t.setVerticalScrollMode(W.QAbstractItemView.ScrollPerPixel)
        t.setItemDelegate(FieldDelegate(t))
        root.addWidget(t)
        self.groups, self.fields = {}, {}
        self.expansion = None
        for name, kind in symbols:
            parts = name.split(".")
            parent = t.invisibleRootItem()
            for i, part in enumerate(parts[:-1], 1):
                prefix = ".".join(parts[:i])
                if prefix not in self.groups:
                    branch = W.QTreeWidgetItem(parent, [part, "struct"])
                    branch.setFlags(Qt.ItemIsEnabled)
                    branch.setToolTip(0, prefix)
                    branch.setTextAlignment(1, Qt.AlignCenter)
                    self.groups[prefix] = branch
                parent = self.groups[prefix]
            leaf = W.QTreeWidgetItem(parent, [parts[-1], kind])
            leaf.setData(0, Qt.UserRole, name)
            leaf.setToolTip(0, name)
            leaf.setTextAlignment(1, Qt.AlignCenter)
            self.fields[name] = leaf
        self.chosen = [n for n in dict.fromkeys(selected) if n in self.fields][:len(COLORS)]
        for path, group in self.groups.items():
            group.setExpanded(any(n.startswith(path + ".") for n in self.chosen))
        t.itemChanged.connect(self.changed)
        t.itemClicked.connect(self.expand_group)
        self.query.textChanged.connect(self.filter)
        self.only.toggled.connect(self.filter)
        bottom = W.QHBoxLayout()
        self.status = W.QLabel()
        bottom.addWidget(self.status,1)
        for text,action in (("清空",self.clear),("取消",self.reject),("确定",self.accept)):
            b = W.QPushButton(text,clicked=action)
            b.setAutoDefault(False)
            bottom.addWidget(b)
        self.ok = b
        self.ok.setObjectName("accept")
        root.addLayout(bottom)
        self.sync()

    def expand_group(self, item, column):
        if item.childCount():
            item.setExpanded(not item.isExpanded())

    def filter(self):
        terms = self.query.text().casefold().split()
        only = self.only.isChecked()
        filtering = bool(terms or only)
        if filtering and self.expansion is None:
            self.expansion = {p for p, g in self.groups.items() if g.isExpanded()}
        for path, leaf in self.fields.items():
            matches = all(word in path.casefold() for word in terms)
            leaf.setHidden(not matches or (only and path not in self.chosen))
        # Visit children first. A filtered result always keeps its full ancestry.
        for path, group in reversed(self.groups.items()):
            visible = any(not group.child(i).isHidden() for i in range(group.childCount()))
            group.setHidden(not visible)
            if filtering:
                group.setExpanded(visible)
            elif self.expansion is not None:
                group.setExpanded(path in self.expansion)
        if not filtering:
            self.expansion = None

    def changed(self, item, column):
        name = item.data(0, Qt.UserRole)
        if not name or column:
            return
        checked = item.checkState(0) == Qt.Checked
        if checked and name not in self.chosen:
            if len(self.chosen) >= len(COLORS):
                with QSignalBlocker(self.tree):
                    item.setCheckState(0, Qt.Unchecked)
                self.status.setText(f"最多同时显示 {len(COLORS)} 路")
                return
            self.chosen.append(name)
        elif not checked and name in self.chosen:
            self.chosen.remove(name)
        self.sync()

    def clear(self):
        self.chosen.clear()
        self.sync()

    def sync(self):
        with QSignalBlocker(self.tree):
            for name, leaf in self.fields.items():
                leaf.setCheckState(0, Qt.Checked if name in self.chosen else Qt.Unchecked)
        self.status.setText(f"示例参数    已选 {len(self.chosen)} / {len(COLORS)}")
        self.ok.setEnabled(bool(self.chosen))
        self.filter()
