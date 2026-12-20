// parking_widget.cpp - slot grid, tickets and pedestrian queue (Module 3)
#include "../parking/parking.h"
#include "pages.h"

#include <QComboBox>
#include <QGridLayout>
#include <QListWidget>
#include <QMouseEvent>
#include <QPainter>
#include <QSpinBox>
#include <signal.h>

static const int COLS = 10;

ParkingView::ParkingView()
{
    setMinimumSize(480, 260);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

void ParkingView::set(const Snapshot &s)
{
    s_ = s;
    bool there = false;
    for (auto &v : s_.list("parking", "veh")) there = there || v.section(':', 0, 0).toInt() == selected_;
    if (!there) selected_ = 0;
    update();
}

QRectF ParkingView::cell(int slot) const
{
    const int n = std::max(1, (int)s_.num("parking", "slots", 40)), rows = (n + COLS - 1) / COLS;
    const double w = width() / double(COLS), h = height() / double(rows);
    return QRectF((slot % COLS) * w + 3, (slot / COLS) * h + 3, w - 6, h - 6);
}

void ParkingView::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const int n = (int)s_.num("parking", "slots", 40);
    for (int i = 0; i < n; i++) {                      // free slots
        p.setPen(QPen(QColor("#2d7a48"), 1.5));
        p.setBrush(QColor("#123524"));
        p.drawRoundedRect(cell(i), 5, 5);
        p.setPen(QColor("#8fc7a4"));
        p.drawText(cell(i).adjusted(6, 3, 0, 0), Qt::AlignLeft | Qt::AlignTop, QString::number(i + 1));
        p.drawText(cell(i), Qt::AlignCenter, "free");
    }
    for (auto &item : s_.list("parking", "veh")) {     // id:type:start:seconds left:duration
        auto x = item.split(':');
        if (x.size() != 5) continue;
        const int id = x[0].toInt(), type = x[1].toInt(), start = x[2].toInt(), size = parkSize(type);
        const double left = x[3].toDouble(), dur = std::max(1.0, x[4].toDouble());
        const QColor col = type == PK_BUS ? QColor("#8a5a12") : type == PK_VAN ? QColor("#553a9c") : QColor("#1f5a96");
        // A vehicle may continue on the next row, so it is drawn as up to two blocks.
        for (int k = 0; k < size;) {
            int e = k;
            while (e + 1 < size && (start + e + 1) % COLS != 0) e++;
            if (start + e >= n) break;
            QRectF r = cell(start + k).united(cell(start + e));
            p.setPen(id == selected_ ? QPen(theme::accent, 3) : QPen(col.lighter(150), 1.5));
            p.setBrush(col);
            p.drawRoundedRect(r, 5, 5);
            if (k == 0) {
                p.setPen(Qt::white);
                p.drawText(r, Qt::AlignCenter, QString("%1 %2\n%3:%4").arg(parkName(type)).arg(id)
                                                   .arg(int(left) / 60).arg(int(left) % 60, 2, 10, QChar('0')));
            }
            QRectF b(r.left() + 5, r.bottom() - 8, (r.width() - 10) * std::min(1.0, left / dur), 4);
            p.setPen(Qt::NoPen);
            p.setBrush(left < 15 ? theme::critical : left < 60 ? theme::warning : QColor("#dfe9f7"));
            p.drawRoundedRect(b, 2, 2);
            k = e + 1;
        }
    }
}

void ParkingView::mousePressEvent(QMouseEvent *e)
{
    selected_ = 0;
    for (auto &item : s_.list("parking", "veh")) {
        auto x = item.split(':');
        if (x.size() != 5) continue;
        for (int k = 0; k < parkSize(x[1].toInt()); k++)
            if (cell(x[2].toInt() + k).contains(e->pos())) selected_ = x[0].toInt();
    }
    update();
}

ParkingPage::ParkingPage(Application &a, Controls &c) : Page(a, c)
{
    auto *v = new QVBoxLayout(this);
    v->setContentsMargins(16, 16, 16, 16);
    v->setSpacing(10);
    auto *tiles = new QGridLayout;
    tiles->setSpacing(10);
    StatTile **t[] = {&occupancy_, &free_, &used_, &rejected_, &frag_, &waiting_};
    const char *names[] = {"Occupancy", "Free slots", "Occupied slots", "Rejected vehicles", "External fragmentation",
                           "Waiting pedestrians"};
    for (int i = 0; i < 6; i++) { *t[i] = new StatTile(names[i]); tiles->addWidget(*t[i], 0, i); }
    v->addLayout(tiles);
    auto *h = new QHBoxLayout;
    h->setSpacing(10);
    auto *lot = new Card("Parking lot (click a vehicle to select it)");
    view_ = new ParkingView;
    lot->body->addWidget(view_, 1);
    h->addWidget(lot, 1);

    auto *side = new QVBoxLayout;
    auto *ctl = new Card("Parking control");
    algo_ = new QComboBox;
    algo_->addItems({"First-Fit", "Best-Fit"});
    ctl->body->addWidget(algo_);
    auto *row = new QHBoxLayout;
    type_ = new QComboBox;
    type_->addItems({"Car (1 slot)", "Van (2 slots)", "Bus (3 slots)"});
    minutes_ = new QSpinBox;
    minutes_->setRange(1, 120);
    minutes_->setValue(5);
    minutes_->setSuffix(" min");
    auto *park = button("Park", "primary");
    row->addWidget(type_, 1);
    row->addWidget(minutes_);
    row->addWidget(park);
    ctl->body->addLayout(row);
    auto *row2 = new QHBoxLayout;
    leave_ = button("Selected vehicle exits");
    sign_ = button("LOT FULL sign");
    sign_->setToolTip("Sends SIGUSR2 to the parking manager");
    row2->addWidget(leave_, 1);
    row2->addWidget(sign_);
    ctl->body->addLayout(row2);
    side->addWidget(ctl);

    auto *ped = new Card("Pedestrians");
    pedText_ = new QLabel("–");
    ped->body->addWidget(pedText_);
    auto *row3 = new QHBoxLayout;
    auto *north = button("Request: north side"), *south = button("Request: south side");
    row3->addWidget(north);
    row3->addWidget(south);
    ped->body->addLayout(row3);
    side->addWidget(ped);

    auto *news = new Card("Notifications");
    news_ = new QListWidget;
    news->body->addWidget(news_);
    side->addWidget(news, 1);
    auto *sw = new QWidget;
    sw->setLayout(side);
    side->setContentsMargins(0, 0, 0, 0);
    sw->setFixedWidth(390);
    h->addWidget(sw);
    v->addLayout(h, 1);

    auto need = [this](bool ok) { if (!ok) ctl_.message("Start the simulation first"); };
    connect(algo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {
        if (!loading_) ctl_.set("alloc_algo", QString::number(i));
    });
    connect(park, &QPushButton::clicked, this, [=] {
        need(app_.send("parking", format("PARK %d %d", type_->currentIndex(), minutes_->value())));
    });
    connect(leave_, &QPushButton::clicked, this, [=] {
        if (view_->selected()) need(app_.send("parking", format("LEAVE %d", view_->selected())));
    });
    connect(sign_, &QPushButton::clicked, this, [=] {
        bool sent = false;
        for (auto &m : app_.managerPids())
            if (m.first == "parking") sent = ::kill(m.second, SIGUSR2) == 0;
        need(sent);
    });
    connect(north, &QPushButton::clicked, this, [=] { need(app_.send("parking", "PED N 1")); });
    connect(south, &QPushButton::clicked, this, [=] { need(app_.send("parking", "PED S 1")); });
}

void ParkingPage::loadConfig(const Config &c)
{
    loading_ = true;
    algo_->setCurrentIndex(c.alloc_algo);
    loading_ = false;
}

void ParkingPage::refresh(const Snapshot &s)
{
    const char *m = "parking";
    view_->set(s);
    leave_->setEnabled(view_->selected() > 0);
    if (!s.has(m, "free")) {
        for (auto *t : {occupancy_, free_, used_, rejected_, frag_, waiting_}) t->set("–");
        pedText_->setText("Press Start.");
        return;
    }
    const double n = s.num(m, "slots", 40), used = s.num(m, "occupied");
    occupancy_->set(QString("%1 %").arg(100 * used / n, 0, 'f', 0), QString("semaphore value %1").arg(s.str(m, "sem")));
    occupancy_->setState(used >= n ? theme::critical : used / n > 0.85 ? theme::warning : theme::good);
    free_->set(s.str(m, "free"), QString("largest gap %1").arg(s.str(m, "largest")));
    used_->set(s.str(m, "occupied"), QString("%1 tickets expired").arg(s.str(m, "expired")));
    rejected_->set(s.str(m, "rejected"), QString("%1 full, %2 no gap").arg(s.str(m, "rejfull"), s.str(m, "rejfrag")));
    frag_->set(QString("%1 %").arg(100 * s.num(m, "frag"), 0, 'f', 0),
               QString("%1 slots wasted in gaps").arg(s.str(m, "wasted")));
    waiting_->set(QString::number(s.num(m, "pedN") + s.num(m, "pedS")), s.num(m, "held") > 0 ? "held: emergency" : "");
    pedText_->setText(QString("North side: %1 waiting     South side: %2 waiting\n"
                              "Served %3, average wait %4 s\nLongest current wait %5 s%6")
                          .arg(s.str(m, "pedN"), s.str(m, "pedS"), s.str(m, "pedserved"))
                          .arg(s.num(m, "pedwait"), 0, 'f', 0).arg(s.num(m, "pedoldest"), 0, 'f', 0)
                          .arg(s.str("intersection", "phase") == "WALK" ? "\nWALK phase is active now" : ""));
    sign_->setText(s.num(m, "closed") > 0 ? "LOT FULL sign: on" : "LOT FULL sign");
}

void ParkingPage::notify(const AppEvent &e)
{
    if (e.module != "parking" || e.type == "EXIT") return;
    const QString t = e.type == "FULL" || e.type == "REJECTED" || e.type == "ERROR" ? "⚠ " : "";
    news_->insertItem(0, t + QString::fromStdString(e.text));
    while (news_->count() > 60) delete news_->takeItem(60);
}
