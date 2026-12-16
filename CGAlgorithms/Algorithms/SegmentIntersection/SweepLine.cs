using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using CGUtilities;

namespace CGAlgorithms.Algorithms.SegmentIntersection
{
    class SweepLine:Algorithm
    {
        private double sweepX;
        private double sweepY;
        private bool beforeEvent;
        private Line minLine;
        private Line maxLine;

        public override void Run(List<CGUtilities.Point> points, List<CGUtilities.Line> lines, List<CGUtilities.Polygon> polygons, ref List<CGUtilities.Point> outPoints, ref List<CGUtilities.Line> outLines, ref List<CGUtilities.Polygon> outPolygons)
        {
            if (outPoints == null)
                outPoints = new List<Point>();
            else
                outPoints.Clear();

            if (lines == null || lines.Count < 2)
                return;

            sweepX = 0;
            sweepY = 0;
            beforeEvent = false;
            minLine = new Line(0, 0, 1, 0);
            maxLine = new Line(0, 0, 1, 0);

            // collect all start and end points
            List<KeyValuePair<Point, Line>> endpoints = new List<KeyValuePair<Point, Line>>();
            for (int k = 0; k < lines.Count; k++)
            {
                Point p1 = lines[k].Start;
                Point p2 = lines[k].End;

                if (p1.Equals(p2))
                    continue;

                // make sure Start is the left endpoint (or lower if vertical)
                if (p1.X > p2.X || (Math.Abs(p1.X - p2.X) <= 1e-9 && p1.Y > p2.Y))
                {
                    Point tmp = p1;
                    p1 = p2;
                    p2 = tmp;
                }

                Line seg = new Line(p1, p2);
                endpoints.Add(new KeyValuePair<Point, Line>(seg.Start, seg));
                endpoints.Add(new KeyValuePair<Point, Line>(seg.End, seg));
            }

            // sort endpoints by X, then Y (starts before ends at the same point)
            endpoints.Sort((a, b) =>
            {
                if (Math.Abs(a.Key.X - b.Key.X) > 1e-9)
                    return a.Key.X.CompareTo(b.Key.X);
                if (Math.Abs(a.Key.Y - b.Key.Y) > 1e-9)
                    return a.Key.Y.CompareTo(b.Key.Y);
                bool aStart = ReferenceEquals(a.Key, a.Value.Start);
                bool bStart = ReferenceEquals(b.Key, b.Value.Start);
                if (aStart != bStart)
                    return aStart ? -1 : 1;
                return 0;
            });

            SortedSet<Line> cur = new SortedSet<Line>(Comparer<Line>.Create(CompareLines));
            SortedSet<Tuple<Point, Line, Line>> events = new SortedSet<Tuple<Point, Line, Line>>(Comparer<Tuple<Point, Line, Line>>.Create(CompareEvents));

            int i = 0;
            while (i < endpoints.Count || events.Count > 0)
            {
                // check if the smallest intersection event comes before the next endpoint
                bool takeEvent;
                if (events.Count == 0)
                {
                    takeEvent = false;
                }
                else if (i >= endpoints.Count)
                {
                    takeEvent = true;
                }
                else
                {
                    Point evPt = events.Min.Item1;
                    Point epPt = endpoints[i].Key;
                    if (Math.Abs(evPt.X - epPt.X) > 1e-7)
                        takeEvent = evPt.X < epPt.X;
                    else if (Math.Abs(evPt.Y - epPt.Y) > 1e-7)
                        takeEvent = evPt.Y < epPt.Y;
                    else
                        takeEvent = true;
                }

                if (takeEvent)
                {
                    Point p = events.Min.Item1;
                    sweepX = p.X;
                    sweepY = p.Y;
                    beforeEvent = true;

                    // collect all lines intersecting at p
                    List<Line> toSwap = new List<Line>();
                    while (events.Count > 0 && Math.Abs(events.Min.Item1.X - p.X) <= 1e-7 && Math.Abs(events.Min.Item1.Y - p.Y) <= 1e-7)
                    {
                        Tuple<Point, Line, Line> ev = events.Min;
                        events.Remove(ev);

                        if (cur.Contains(ev.Item2) && !toSwap.Contains(ev.Item2))
                            toSwap.Add(ev.Item2);
                        if (cur.Contains(ev.Item3) && !toSwap.Contains(ev.Item3))
                            toSwap.Add(ev.Item3);
                    }

                    if (toSwap.Count >= 2)
                    {
                        // remove in pre-intersection order, then re-insert in post-intersection order
                        foreach (Line s in toSwap)
                            cur.Remove(s);

                        beforeEvent = false;

                        Line newLow = toSwap[0];
                        Line newHigh = toSwap[0];
                        for (int k = 1; k < toSwap.Count; k++)
                        {
                            if (CompareLines(toSwap[k], newLow) < 0) newLow = toSwap[k];
                            if (CompareLines(toSwap[k], newHigh) > 0) newHigh = toSwap[k];
                        }

                        Line below = cur.GetViewBetween(minLine, newLow).Max;
                        Line above = cur.GetViewBetween(newHigh, maxLine).Min;

                        foreach (Line s in toSwap)
                            cur.Add(s);

                        CheckIntersection(below, newLow, p, events, outPoints);
                        CheckIntersection(newHigh, above, p, events, outPoints);
                    }
                }
                else
                {
                    KeyValuePair<Point, Line> ep = endpoints[i];
                    i++;

                    Point p = ep.Key;
                    Line seg = ep.Value;
                    sweepX = p.X;
                    sweepY = p.Y;
                    beforeEvent = false;

                    if (ReferenceEquals(p, seg.Start))
                    {
                        // start point: add line to tree and check neighbors
                        Line below = cur.GetViewBetween(minLine, seg).Max;
                        Line above = cur.GetViewBetween(seg, maxLine).Min;
                        cur.Add(seg);

                        CheckIntersection(below, seg, p, events, outPoints);
                        CheckIntersection(seg, above, p, events, outPoints);
                    }
                    else
                    {
                        // end point: remove line from tree and check neighbors
                        if (!cur.Remove(seg))
                        {
                            beforeEvent = true;
                            cur.Remove(seg);
                            beforeEvent = false;
                        }

                        Line below = cur.GetViewBetween(minLine, seg).Max;
                        Line above = cur.GetViewBetween(seg, maxLine).Min;
                        CheckIntersection(below, above, p, events, outPoints);
                    }
                }
            }
        }

        private double GetY(Line s, double x)
        {
            if (Math.Abs(s.End.X - s.Start.X) <= 1e-9)
            {
                if (sweepY < s.Start.Y) return s.Start.Y;
                if (sweepY > s.End.Y) return s.End.Y;
                return sweepY;
            }
            return s.Start.Y + (s.End.Y - s.Start.Y) * (x - s.Start.X) / (s.End.X - s.Start.X);
        }

        private double GetSlope(Line s)
        {
            if (Math.Abs(s.End.X - s.Start.X) <= 1e-9)
                return double.PositiveInfinity;
            return (s.End.Y - s.Start.Y) / (s.End.X - s.Start.X);
        }

        private int CompareLines(Line a, Line b)
        {
            if (ReferenceEquals(a, b)) return 0;
            if (ReferenceEquals(a, minLine) || ReferenceEquals(b, maxLine)) return -1;
            if (ReferenceEquals(a, maxLine) || ReferenceEquals(b, minLine)) return 1;

            double ya = GetY(a, sweepX);
            double yb = GetY(b, sweepX);
            if (Math.Abs(ya - yb) > 1e-9)
                return ya.CompareTo(yb);

            double sa = GetSlope(a);
            double sb = GetSlope(b);
            if (Math.Abs(sa - sb) > 1e-9 && !(double.IsPositiveInfinity(sa) && double.IsPositiveInfinity(sb)))
                return beforeEvent ? sb.CompareTo(sa) : sa.CompareTo(sb);

            int cmp = a.Start.X.CompareTo(b.Start.X);
            if (cmp != 0) return cmp;
            cmp = a.Start.Y.CompareTo(b.Start.Y);
            if (cmp != 0) return cmp;
            cmp = a.End.X.CompareTo(b.End.X);
            if (cmp != 0) return cmp;
            cmp = a.End.Y.CompareTo(b.End.Y);
            if (cmp != 0) return cmp;
            return a.GetHashCode().CompareTo(b.GetHashCode());
        }

        private int CompareEvents(Tuple<Point, Line, Line> a, Tuple<Point, Line, Line> b)
        {
            if (Math.Abs(a.Item1.X - b.Item1.X) > 1e-9)
                return a.Item1.X.CompareTo(b.Item1.X);
            if (Math.Abs(a.Item1.Y - b.Item1.Y) > 1e-9)
                return a.Item1.Y.CompareTo(b.Item1.Y);

            int a1 = a.Item2.GetHashCode(), a2 = a.Item3.GetHashCode();
            if (a1 > a2) { int t = a1; a1 = a2; a2 = t; }
            int b1 = b.Item2.GetHashCode(), b2 = b.Item3.GetHashCode();
            if (b1 > b2) { int t = b1; b1 = b2; b2 = t; }

            int cmp = a1.CompareTo(b1);
            if (cmp != 0) return cmp;
            return a2.CompareTo(b2);
        }

        private Point GetIntersection(Line s1, Line s2)
        {
            if (Math.Max(s1.Start.X, s1.End.X) < Math.Min(s2.Start.X, s2.End.X) - 1e-9 ||
                Math.Max(s2.Start.X, s2.End.X) < Math.Min(s1.Start.X, s1.End.X) - 1e-9 ||
                Math.Max(s1.Start.Y, s1.End.Y) < Math.Min(s2.Start.Y, s2.End.Y) - 1e-9 ||
                Math.Max(s2.Start.Y, s2.End.Y) < Math.Min(s1.Start.Y, s1.End.Y) - 1e-9)
                return null;

            double x1 = s1.Start.X, y1 = s1.Start.Y, x2 = s1.End.X, y2 = s1.End.Y;
            double x3 = s2.Start.X, y3 = s2.Start.Y, x4 = s2.End.X, y4 = s2.End.Y;

            double denom = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);
            if (Math.Abs(denom) <= 1e-9)
            {
                if (s1.Start.Equals(s2.Start) || s1.Start.Equals(s2.End)) return s1.Start;
                if (s1.End.Equals(s2.Start) || s1.End.Equals(s2.End)) return s1.End;
                return null;
            }

            double t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / denom;
            double u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / denom;

            if (t >= -1e-9 && t <= 1.0 + 1e-9 && u >= -1e-9 && u <= 1.0 + 1e-9)
                return new Point(x1 + t * (x2 - x1), y1 + t * (y2 - y1));

            return null;
        }

        private void CheckIntersection(Line lowLine, Line highLine, Point curPt, SortedSet<Tuple<Point, Line, Line>> events, List<Point> outPoints)
        {
            if (lowLine == null || highLine == null)
                return;

            Point inter = GetIntersection(lowLine, highLine);
            if (inter == null)
                return;

            if (!outPoints.Any(pt => pt.Equals(inter)))
                outPoints.Add(inter);

            if (GetSlope(lowLine) > GetSlope(highLine) + 1e-9 &&
                (inter.X > curPt.X + 1e-7 || (Math.Abs(inter.X - curPt.X) <= 1e-7 && inter.Y >= curPt.Y - 1e-7)))
            {
                events.Add(Tuple.Create(inter, lowLine, highLine));
            }
        }

        public override string ToString()
        {
            return "Sweep Line";
        }
    }
}
