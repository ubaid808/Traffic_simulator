// corridor_widget.cpp - green wave: road view and time-space diagram (Module 2)
#include "../corridor/green_wave.h"
#include "pages.h"

#include <QComboBox>
#include <QGridLayout>
#include <QPainter>
#include <QPainterPath>
#include <QSlider>
#include <QTime>
#include <cmath>

void CorridorRoadView::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), QColor("#12301f"));
    const char *m = "corridor";
    const int n = (int)s_.num(m, "n", 4);
    const double spacing = s_.num(m, "spacing", 300), y = height() * 0.5, rh = 22;
    const double total = spacing * (n - 1), left = 70, right = width() - 70;
    auto X = [&](double d) { return left + d / total * (right - left); };
    p.setPen(Qt::NoPen);
    p.setBrush(theme::road);
    p.drawRect(QRectF(0, y - rh, width(), 2 * rh));
    auto st = s_.list(m, "jst"), off = s_.list(m, "off");
    for (int j = 0; j < n; j++) p.drawRect(QRectF(X(j * spacing) - 15, 0, 30, height()));
    p.setPen(QPen(QColor("#d8c25a"), 1, Qt::DashLine));
    p.drawLine(QPointF(0, y), QPointF(width(), y));
    for (int j = 0; j < n; j++) {
        const double x = X(j * spacing);
        const QString c = j < st.size() ? st[j] : "RED";
        const QColor col = c == "GREEN" ? theme::good : c == "YELLOW" ? theme::warning : theme::critical;
        p.setPen(QPen(QColor("#0b0f16"), 3));
        p.setBrush(col);
        p.drawEllipse(QPointF(x - 26, y - rh - 14), 9, 9);
        p.setPen(Qt::white);
        p.drawText(QRectF(x - 60, 4, 120, 18), Qt::AlignCenter, QString("Junction %1").arg(j + 1));
        p.drawText(QRectF(x - 70, height() - 40, 140, 18), Qt::AlignCenter,
                   j < off.size() ? QString("offset %1 s").arg(off[j].toDouble(), 0, 'f', 1) : "");
        p.drawText(QRectF(x - 60, height() - 22, 120, 18), Qt::AlignCenter, c.toLower());
    }
    for (auto &g : s_.list(m, "plat")) {                 // position:count
        auto a = g.split(':');
        if (a.size() != 2) continue;
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#7cc4f5"));
        for (int i = 0; i < a[1].toInt(); i++)
            p.drawRoundedRect(QRectF(X(a[0].toDouble()) - 18 - i * 6, y - 15 + (i % 2) * 7, 5, 4.5), 1, 1);
    }
    const double e = s_.num(m, "emgpos", -1);
    if (e >= 0) {
        p.setBrush(Qt::white);
        p.setPen(QPen(QTime::currentTime().msec() / 250 % 2 ? QColor("#3987e5") : theme::critical, 3));
        p.drawRoundedRect(QRectF(X(std::min(e, total)) - 12, y - 17, 24, 12), 3, 3);
    }
}

void TimeSpaceView::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), theme::surface);
    const char *m = "corridor";
    p.setPen(theme::ink);
    QFont f = font();
    f.setBold(true);
    p.setFont(f);
    p.drawText(QPointF(12, 20), "Time-space diagram");
    f.setBold(false);
    p.setFont(f);
    auto off = s_.list(m, "off");
    const QRectF q = QRectF(rect()).adjusted(92, 36, -18, -42);
    p.setPen(theme::dim);
    p.drawText(QRectF(q.left(), q.bottom() + 22, q.width(), 18), Qt::AlignCenter, "Simulated time (s)");
    if (off.size() < 2) {
        p.drawText(rect(), Qt::AlignCenter, "The diagram appears when the corridor runs.");
        return;
    }
    const double now = s_.num(m, "t"), C = s_.num(m, "cycle", 50), G = s_.num(m, "green", 20), Yl = s_.num(m, "yellow", 3),
                 ref = s_.num(m, "ref"), v = s_.num(m, "speed", 15), d = s_.num(m, "spacing", 300);
    const int n = off.size();
    const double t0 = now - 0.6 * C, t1 = now + 2.4 * C;
    auto X = [&](double t) { return q.left() + (t - t0) / (t1 - t0) * q.width(); };
    auto Y = [&](double dist) { return q.bottom() - dist / (d * (n - 1)) * q.height(); };
    // The band: start times at junction 1 for which every junction is green.
    std::vector<double> o;
    for (auto &x : off) o.push_back(x.toDouble());
    double lo = 0, hi = G;
    for (int i = 1; i < n; i++) {
        double s = offsetDifference(o[i], i * d / v, C);
        lo = std::max(lo, s);
        hi = std::min(hi, s + G);
    }
    p.save();
    p.setClipRect(q.adjusted(0, -6, 0, 6));
    const double base = ref + std::floor((t0 - ref) / C - 2) * C, D = d * (n - 1);
    for (double s = base; s < t1; s += C) {
        if (hi > lo) {
            QPolygonF band({{X(s + lo), Y(0)}, {X(s + hi), Y(0)}, {X(s + hi + D / v), Y(D)}, {X(s + lo + D / v), Y(D)}});
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(53, 182, 230, 60));
            p.drawPolygon(band);
        }
        for (int i = 0; i < n; i++) {
            const double g = s + o[i], y = Y(i * d);
            auto bar = [&](double a, double b, const QColor &c) {
                p.setPen(QPen(c, 6, Qt::SolidLine, Qt::FlatCap));
                p.drawLine(QPointF(X(a), y), QPointF(X(b), y));
            };
            bar(g, g + G, theme::good);
            bar(g + G, g + G + Yl, theme::warning);
            bar(g + G + Yl, g + C, QColor("#7a2a30"));
        }
    }
    p.setPen(QPen(theme::ink, 1.5, Qt::DashLine));
    p.drawLine(QPointF(X(now), q.top()), QPointF(X(now), q.bottom()));
    p.restore();
    p.setPen(theme::dim);
    p.drawText(QPointF(X(now) + 5, q.top() - 8), "now");
    for (int i = 0; i < n; i++)
        p.drawText(QRectF(4, Y(i * d) - 9, 82, 18), Qt::AlignRight | Qt::AlignVCenter,
                   QString("J%1  %2 m").arg(i + 1).arg(i * d));
    for (double t = std::ceil(t0 / 20) * 20; t <= t1; t += 20)
        if (t >= 0) p.drawText(QRectF(X(t) - 25, q.bottom() + 6, 50, 16), Qt::AlignCenter, QString::number(t));
    double x = width() - 420;                            // legend
    auto key = [&](const QColor &c, const QString &t) {
        p.setPen(Qt::NoPen);
        p.setBrush(c);
        p.drawRect(QRectF(x, 12, 14, 8));
        p.setPen(theme::dim);
        p.drawText(QPointF(x + 19, 20), t);
        x += 30 + p.fontMetrics().horizontalAdvance(t);
    };
    key(theme::good, "green");
    key(theme::warning, "yellow");
    key(QColor("#7a2a30"), "red");
    key(QColor(53, 182, 230, 110), QString("green wave at %1 m/s").arg(v, 0, 'f', 1));
}

CorridorPage::CorridorPage(Application &a, Controls &c) : Page(a, c)
{
    auto *v = new QVBoxLayout(this);
    v->setContentsMargins(16, 16, 16, 16);
    v->setSpacing(10);
    auto *g = new QGridLayout;
    g->setSpacing(10);
    StatTile **t[] = {&band_, &stops_, &travel_, &speed_, &cycle_, &sync_};
    const char *names[] = {"Green bandwidth", "Stops per vehicle", "Corridor travel time", "Vehicle speed", "Cycle length",
                           "Synchronisation"};
    for (int i = 0; i < 6; i++) { *t[i] = new StatTile(names[i]); g->addWidget(*t[i], 0, i); }
    v->addLayout(g);
    road_ = new CorridorRoadView;
    v->addWidget(road_, 2);
    diagram_ = new TimeSpaceView;
    v->addWidget(diagram_, 3);

    auto *card = new Card("");
    auto *h = new QHBoxLayout;
    bar = new ControlBar(c, false);
    h->addWidget(bar);
    algo_ = new QComboBox;
    algo_->addItems({"Fixed offsets", "Speed-adaptive offsets"});
    h->addWidget(algo_);
    auto slider = [&](int lo, int hi, QLabel *&l) {
        auto *s = new QSlider(Qt::Horizontal);
        s->setRange(lo, hi);
        l = new QLabel;
        auto *box = new QVBoxLayout;
        box->addWidget(l);
        box->addWidget(s);
        h->addLayout(box, 1);
        return s;
    };
    volume_ = slider(0, 60, volumeText_);
    traffic_ = slider(8, 25, trafficText_);
    auto *sync = button("Resynchronize");
    h->addWidget(sync);
    card->body->addLayout(h);
    v->addWidget(card);

    connect(algo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {
        if (!loading_) ctl_.set("offset_algo", QString::number(i));
    });
    connect(volume_, &QSlider::valueChanged, this, [this](int x) {
        volumeText_->setText(QString("Volume %1 vehicles/min").arg(x));
        if (!loading_) ctl_.set("volume", QString::number(x));
    });
    connect(traffic_, &QSlider::valueChanged, this, [this](int x) {
        trafficText_->setText(QString("Real speed %1 m/s").arg(x));
        if (!loading_) ctl_.set("traffic_speed", QString::number(x));
    });
    connect(sync, &QPushButton::clicked, this, [this] {
        ctl_.message(app_.send("corridor", "RESYNC") ? "SIGUSR1 sent to all junction processes" : "Start the simulation first");
    });
}

void CorridorPage::loadConfig(const Config &c)
{
    loading_ = true;
    algo_->setCurrentIndex(c.offset_algo);
    volume_->setValue((int)c.volume);
    traffic_->setValue((int)c.traffic_speed);
    volumeText_->setText(QString("Volume %1 vehicles/min").arg(c.volume));
    trafficText_->setText(QString("Real speed %1 m/s").arg(c.traffic_speed));
    loading_ = false;
}

void CorridorPage::refresh(const Snapshot &s)
{
    road_->set(s);
    diagram_->set(s);
    const char *m = "corridor";
    if (!s.has(m, "band")) {
        for (auto *t : {band_, stops_, travel_, speed_, cycle_, sync_}) t->set("–");
        return;
    }
    band_->set(QString("%1 s").arg(s.num(m, "band"), 0, 'f', 1), QString("of %1 s green").arg(s.num(m, "green")));
    stops_->set(QString::number(s.num(m, "stops"), 'f', 2), s.str(m, "done") + " vehicles finished");
    travel_->set(QString("%1 s").arg(s.num(m, "travel"), 0, 'f', 0),
                 QString("%1 s without stops").arg(s.num(m, "spacing") * (s.num(m, "n") - 1) / std::max(1.0, s.num(m, "speed")), 0, 'f', 0));
    speed_->set(QString("%1 m/s").arg(s.num(m, "speed"), 0, 'f', 1),
                s.num(m, "measured") > 0 ? QString("last 5 platoons: %1").arg(s.num(m, "measured"), 0, 'f', 1) : "not measured yet");
    cycle_->set(QString("%1 s").arg(s.num(m, "cycle")), QString("design speed %1 m/s").arg(s.num(m, "design")));
    const bool emg = s.num(m, "emg") > 0, ok = s.num(m, "synced") > 0;
    sync_->set(emg ? "Emergency" : ok ? "In step" : "Waiting", QString("%1 resyncs (SIGUSR1)").arg(s.str(m, "resyncs")));
    sync_->setState(emg ? theme::critical : ok ? theme::good : theme::warning);
}
