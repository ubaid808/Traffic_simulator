// intersection_widget.cpp - animated four-way intersection (Module 1)
#include "pages.h"

#include <QComboBox>
#include <QFormLayout>
#include <QPainter>
#include <QScrollArea>
#include <QSlider>
#include <QSpinBox>
#include <QTime>

IntersectionView::IntersectionView()
{
    setMinimumSize(420, 420);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

// Coordinates are in [-1, 1]. Traffic drives on the left, as in Pakistan.
// For each lane: driving direction and sideways position.
static const double DX[4] = {0, 0, -1, 1}, DY[4] = {1, -1, 0, 0};
static const double SX[4] = {1, -1, 0, 0}, SY[4] = {0, 0, 1, -1};
static const double ROAD = 0.24, SIDE = 0.12, STOP = 0.32;

void IntersectionView::vehicle(QPainter &p, double x, double y, int lane, int type, double u, bool late)
{
    static const double len[] = {0.045, 0.075, 0.125, 0.09}, wid[] = {0.025, 0.045, 0.055, 0.05};
    static const QColor col[] = {QColor("#c9b6ff"), QColor("#7cc4f5"), QColor("#f0c05a"), QColor("#ffffff")};
    p.save();
    p.translate(x * u, y * u);
    if (lane <= LANE_S) p.rotate(90);
    QRectF r(-len[type] * u / 2, -wid[type] * u / 2, len[type] * u, wid[type] * u);
    p.setPen(late ? QPen(theme::critical, 2) : QPen(Qt::NoPen));
    p.setBrush(col[type]);
    p.drawRoundedRect(r, 3, 3);
    if (type == VT_EMERGENCY) {                       // red cross and flashing light
        p.setPen(Qt::NoPen);
        p.setBrush(theme::critical);
        p.drawRect(QRectF(-r.width() * 0.06, -r.height() * 0.35, r.width() * 0.12, r.height() * 0.7));
        p.drawRect(QRectF(-r.height() * 0.35, -r.height() * 0.1, r.height() * 0.7, r.height() * 0.2));
        p.setBrush(QTime::currentTime().msec() / 250 % 2 ? QColor("#3987e5") : theme::critical);
        p.drawEllipse(r.center() + QPointF(r.width() * 0.33, 0), r.height() * 0.2, r.height() * 0.2);
    }
    p.restore();
}

void IntersectionView::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const double u = std::min(width(), height()) / 2.0;
    p.fillRect(rect(), QColor("#12301f"));
    p.translate(width() / 2.0, height() / 2.0);
    const double w = width() / 2.0, h = height() / 2.0, r = ROAD * u;
    p.setPen(Qt::NoPen);
    p.setBrush(theme::road);
    p.drawRect(QRectF(-r, -h, 2 * r, 2 * h));
    p.drawRect(QRectF(-w, -r, 2 * w, 2 * r));
    p.setPen(QPen(QColor("#d8c25a"), 2, Qt::DashLine));
    p.drawLine(QPointF(0, -h), QPointF(0, -STOP * u));
    p.drawLine(QPointF(0, STOP * u), QPointF(0, h));
    p.drawLine(QPointF(-w, 0), QPointF(-STOP * u, 0));
    p.drawLine(QPointF(STOP * u, 0), QPointF(w, 0));

    const QString ph = s_.str("intersection", "phase", "ALL_RED_1");
    const bool walk = ph == "WALK", clear = ph == "PED_CLEAR";
    // Zebra crossings on the north and south side.
    for (int side : {-1, 1})
        for (int i = -5; i <= 5; i++) {
            p.setPen(Qt::NoPen);
            p.setBrush(walk ? QColor("#e8f5ec") : QColor("#8b95a5"));
            p.drawRect(QRectF(i * r / 5.6 - r * 0.05, side * (ROAD + 0.04) * u - 0.022 * u, r * 0.1, 0.044 * u));
        }
    QFont f = font();
    f.setPixelSize(std::max(11, int(u * 0.045)));
    for (int l = 0; l < 4; l++) {
        const bool ns = l <= LANE_S;
        const bool green = ph == (ns ? "NS_GREEN" : "EW_GREEN") || ph == (ns ? "EMG_NS" : "EMG_EW");
        const bool yellow = ph == (ns ? "NS_YELLOW" : "EW_YELLOW");
        // Stop line, then the traffic light beside the road.
        const double cx = SX[l] * SIDE, cy = SY[l] * SIDE;
        p.setPen(QPen(Qt::white, 3));
        if (ns) p.drawLine(QPointF(std::min(0.0, SX[l] * ROAD) * u, -DY[l] * STOP * u),
                           QPointF(std::max(0.0, SX[l] * ROAD) * u, -DY[l] * STOP * u));
        else p.drawLine(QPointF(-DX[l] * STOP * u, std::min(0.0, SY[l] * ROAD) * u),
                        QPointF(-DX[l] * STOP * u, std::max(0.0, SY[l] * ROAD) * u));
        QPointF lp((-DX[l] * (STOP + 0.07) + SX[l] * (ROAD + 0.08)) * u, (-DY[l] * (STOP + 0.07) + SY[l] * (ROAD + 0.08)) * u);
        const double d = 0.04 * u;
        p.setPen(QPen(theme::line, 1));
        p.setBrush(QColor("#0b0f16"));
        p.drawRoundedRect(QRectF(lp.x() - d, lp.y() - 2.7 * d, 2 * d, 5.4 * d), 5, 5);
        const QColor lamp[3] = {!green && !yellow ? theme::critical : QColor("#3a1518"), yellow ? theme::warning : QColor("#3a2e10"),
                                green ? theme::good : QColor("#10341b")};
        p.setPen(Qt::NoPen);
        for (int i = 0; i < 3; i++) {
            p.setBrush(lamp[i]);
            p.drawEllipse(lp + QPointF(0, (i - 1) * 1.7 * d), 0.72 * d, 0.72 * d);
        }
        // Waiting vehicles, then "+n" for those that do not fit.
        const char *key[] = {"listN", "listS", "listE", "listW"}, *qk[] = {"qN", "qS", "qE", "qW"};
        double at = STOP + 0.02;
        const double edge = (ns ? h : w) / u - 0.03;
        int shown = 0;
        for (auto &item : s_.list("intersection", key[l])) {
            auto x = item.split(':');
            if (x.size() != 3) continue;
            const int type = x[1].toInt() & 3;
            static const double len[] = {0.045, 0.075, 0.125, 0.09};
            if (at + len[type] > edge) break;
            at += len[type] / 2;
            vehicle(p, -DX[l] * at + cx, -DY[l] * at + cy, l, type, u, x[2].toDouble() > 60);
            at += len[type] / 2 + 0.02;
            shown++;
        }
        for (auto &item : s_.list("intersection", "incoming")) {
            auto x = item.split(':');
            if (x.size() != 3 || x[1].toInt() != l) continue;
            double pos = edge - (edge - at) * x[2].toDouble() * 0.9;
            vehicle(p, -DX[l] * pos + cx, -DY[l] * pos + cy, l, VT_EMERGENCY, u, false);
        }
        const int q = (int)s_.num("intersection", qk[l]);
        static const char *names[] = {"North", "South", "East", "West"};
        p.setFont(f);
        p.setPen(Qt::white);
        QString t = QString("%1: %2").arg(names[l]).arg(q) + (q > shown ? QString(" (+%1)").arg(q - shown) : "");
        QPointF tp((-DX[l] * 0.82 - SX[l] * 0.0) * u, (-DY[l] * 0.9) * u);
        const double tw = p.fontMetrics().horizontalAdvance(t);
        if (ns) p.drawText(QPointF(SX[l] > 0 ? r + 8 : -r - 8 - tw, tp.y()), t);
        else p.drawText(QPointF(tp.x() - tw / 2, SY[l] > 0 ? r + 20 : -r - 10), t);
    }
    for (auto &item : s_.list("intersection", "cross")) {          // id:lane:type:progress
        auto x = item.split(':');
        if (x.size() != 4) continue;
        const int l = x[1].toInt() & 3;
        const double pos = STOP - x[3].toDouble() * (2 * STOP + 0.1);
        vehicle(p, -DX[l] * pos + SX[l] * SIDE, -DY[l] * pos + SY[l] * SIDE, l, x[2].toInt() & 3, u, false);
    }
    if (walk || clear) {                                           // people on the crossings
        const double left = s_.num("intersection", "left");
        const double done = walk ? 0.8 * (1 - left / 8) : 0.8 + 0.2 * (1 - left / 3);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#ffd9b0"));
        for (int side : {-1, 1})
            for (int i = 0; i < 4; i++)
                p.drawEllipse(QPointF((-1 + 2 * std::min(1.0, done)) * r + (i - 1.5) * 0.035 * u,
                                      side * (ROAD + 0.04) * u + (i % 2 ? 0.012 : -0.012) * u), 0.013 * u, 0.013 * u);
    }
}

IntersectionPage::IntersectionPage(Application &a, Controls &c) : Page(a, c)
{
    auto *h = new QHBoxLayout(this);
    h->setContentsMargins(16, 16, 16, 16);
    h->setSpacing(12);
    view_ = new IntersectionView;
    h->addWidget(view_, 1);

    auto *side = new QWidget;
    auto *v = new QVBoxLayout(side);
    v->setContentsMargins(0, 0, 6, 0);
    v->setSpacing(10);
    auto *now = new Card("Signal");
    phase_ = new QLabel("–");
    phase_->setObjectName("tileValue");
    timer_ = dimLabel("");
    now->body->addWidget(phase_);
    now->body->addWidget(timer_);
    bar = new ControlBar(c, false);
    now->body->addWidget(bar);
    v->addWidget(now);

    auto *ctl = new Card("Control");
    auto *f = new QFormLayout;
    algo_ = new QComboBox;
    algo_->addItems({"Round-Robin", "Longest-Queue-First"});
    f->addRow("Algorithm", algo_);
    rate_ = new QSlider(Qt::Horizontal);
    rate_->setRange(0, 120);
    rateText_ = new QLabel;
    f->addRow("Arrival rate", rate_);
    f->addRow("", rateText_);
    auto spin = [&](const char *name, int lo, int hi) {
        auto *s = new QSpinBox;
        s->setRange(lo, hi);
        s->setSuffix(" s");
        f->addRow(name, s);
        return s;
    };
    green_ = spin("Green", 5, 120);
    yellow_ = spin("Yellow", 2, 10);
    red_ = spin("All red", 1, 10);
    ctl->body->addLayout(f);
    v->addWidget(ctl);

    auto *add = new Card("Add a vehicle");
    auto *row = new QHBoxLayout;
    lane_ = new QComboBox;
    lane_->addItems({"North", "South", "East", "West"});
    type_ = new QComboBox;
    type_->addItems({"Motorcycle", "Car", "Bus"});
    type_->setCurrentIndex(1);
    auto *addB = button("Add");
    row->addWidget(lane_);
    row->addWidget(type_);
    row->addWidget(addB);
    add->body->addLayout(row);
    auto *row2 = new QHBoxLayout;
    emgLane_ = new QComboBox;
    emgLane_->addItems({"North", "South", "East", "West"});
    auto *emg = button("Emergency vehicle", "danger");
    row2->addWidget(emgLane_);
    row2->addWidget(emg, 1);
    add->body->addLayout(row2);
    v->addWidget(add);

    auto *st = new Card("Live statistics");
    stats_ = new QLabel("–");
    stats_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    alert_ = new QLabel;
    alert_->setWordWrap(true);
    st->body->addWidget(stats_);
    st->body->addWidget(alert_);
    v->addWidget(st);
    v->addStretch(1);
    auto *scroll = new QScrollArea;
    scroll->setWidget(side);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    scroll->setFixedWidth(390);
    h->addWidget(scroll);

    connect(algo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {
        if (!loading_) ctl_.set("sched_algo", QString::number(i));
    });
    connect(rate_, &QSlider::valueChanged, this, [this](int x) {
        rateText_->setText(QString("%1 vehicles per simulated minute").arg(x));
        if (!loading_) ctl_.set("veh_rate", QString::number(x));
    });
    auto bind = [this](QSpinBox *s, const char *key) {
        s->setKeyboardTracking(false);                // only complete numbers are sent
        connect(s, QOverload<int>::of(&QSpinBox::valueChanged), this, [this, key](int x) {
            if (!loading_) ctl_.set(key, QString::number(x));
        });
    };
    bind(green_, "green");
    bind(yellow_, "yellow");
    bind(red_, "all_red");
    connect(addB, &QPushButton::clicked, this, [this] {
        if (!app_.send("intersection", format("ADD %s %d", laneName(lane_->currentIndex()), type_->currentIndex())))
            ctl_.message("Start the simulation first");
    });
    connect(emg, &QPushButton::clicked, this, [this] {
        if (!app_.emergency(laneName(emgLane_->currentIndex()), true)) ctl_.message("Start the simulation first");
    });
}

void IntersectionPage::loadConfig(const Config &c)
{
    loading_ = true;
    algo_->setCurrentIndex(c.sched_algo);
    rate_->setValue((int)c.veh_rate);
    rateText_->setText(QString("%1 vehicles per simulated minute").arg(c.veh_rate));
    green_->setValue((int)c.green);
    yellow_->setValue((int)c.yellow);
    red_->setValue((int)c.all_red);
    loading_ = false;
}

void IntersectionPage::refresh(const Snapshot &s)
{
    view_->set(s);
    const char *m = "intersection";
    static const QHash<QString, QString> name = {
        {"NS_GREEN", "North-South green"}, {"NS_YELLOW", "North-South yellow"}, {"ALL_RED_1", "All red"},
        {"EW_GREEN", "East-West green"}, {"EW_YELLOW", "East-West yellow"}, {"ALL_RED_2", "All red"},
        {"WALK", "Pedestrians walk"}, {"PED_CLEAR", "Pedestrian clearance"},
        {"EMG_NS", "Emergency: North-South"}, {"EMG_EW", "Emergency: East-West"}};
    phase_->setText(name.value(s.str(m, "phase"), "–"));
    timer_->setText(s.str(m, "phase").startsWith("EMG") ? "held until the vehicle has passed"
                    : s.has(m, "left") ? QString("%1 s left").arg(s.num(m, "left"), 0, 'f', 0) : "");
    if (!s.has(m, "generated")) { stats_->setText("Press Start."); alert_->clear(); return; }
    stats_->setText(QString("Generated %1, served %2, waiting %3\n"
                            "Served N %4   S %5   E %6   W %7\n"
                            "Average wait %8 s, longest %9 s\n"
                            "Longest queue so far %10\n"
                            "Junction box: %11 of 2 places free (semaphore)")
                        .arg(s.str(m, "generated"), s.str(m, "served"), s.str(m, "waiting"), s.str(m, "servedN"),
                             s.str(m, "servedS"), s.str(m, "servedE"), s.str(m, "servedW"))
                        .arg(s.num(m, "avgwait"), 0, 'f', 1).arg(s.num(m, "maxwait"), 0, 'f', 0)
                        .arg(s.str(m, "maxq"), s.str(m, "sem")));
    const double old = s.num(m, "oldest");
    alert_->setText(old > 60 ? QString("⚠ A vehicle has been waiting for %1 s (red outline).").arg(old, 0, 'f', 0) : "");
}
