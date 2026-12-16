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
        private double curX;
        private double curY;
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

            curX = 0;
            curY = 0;
            beforeEvent = false;
            minLine = new Line(0, 0, 1, 0);
            maxLine = new Line(0, 0, 1, 0);

            // event queue Q sorted by x then y
            SortedSet<Point> eq = new SortedSet<Point>(Comparer<Point>.Create(ComparePoints));
            Dictionary<Point, List<Line>> starts = new Dictionary<Point, List<Line>>();

            for (int i = 0; i < lines.Count; i++)
            {
                Point p1 = lines[i].Start;
                Point p2 = lines[i].End;

                if (p1.Equals(p2))
                    continue;

                // make sure Start is left endpoint (or lower endpoint if vertical)
                if (p1.X > p2.X || (Math.Abs(p1.X - p2.X) <= 1e-9 && p1.Y > p2.Y))
                {
                    Point tmp = p1;
                    p1 = p2;
                    p2 = tmp;
                }

                Line seg = new Line(p1, p2);
                AddEvent(eq, starts, seg.Start, seg);
                eq.Add(seg.End);
            }

            // sweep line status tree T
            SortedSet<Line> T = new SortedSet<Line>(Comparer<Line>.Create(CompareLines));

            while (eq.Count > 0)
            {
                Point p = eq.Min;
                eq.Remove(p);

                curX = p.X;
                curY = p.Y;

                List<Line> L = starts.ContainsKey(p) ? starts[p] : new List<Line>();
                List<Line> R = new List<Line>();
                List<Line> C = new List<Line>();

                // find lines in T that contain p (split into R and C)
                beforeEvent = true;
                if (T.Count > 0)
                {
                    Line low = new Line(p.X, p.Y - 1e-5, p.X + 1, p.Y - 1e-5);
                    Line high = new Line(p.X, p.Y + 1e-5, p.X + 1, p.Y + 1e-5);

                    foreach (Line s in T.GetViewBetween(low, high))
                    {
                        if (s.End.Equals(p))
                            R.Add(s);
                        else if (PointOnLine(p, s))
                            C.Add(s);
                    }
                }

                // more than one line at p means intersection
                if (L.Count + R.Count + C.Count > 1)
                {
                    if (!outPoints.Any(pt => pt.Equals(p)))
                        outPoints.Add(p);
                }

                // remove R and C from status using order before p
                beforeEvent = true;
                foreach (Line s in R) T.Remove(s);
                foreach (Line s in C) T.Remove(s);

                // get neighbors below and above p before inserting L and C
                beforeEvent = false;
                Line dummy = new Line(p.X, p.Y, p.X + 1, p.Y);
                Line sb = T.GetViewBetween(minLine, dummy).Max;
                Line sa = T.GetViewBetween(dummy, maxLine).Min;

                // insert L and C into status using order after p
                List<Line> LC = new List<Line>();
                LC.AddRange(L);
                LC.AddRange(C);
                foreach (Line s in LC) T.Add(s);

                // check new adjacent pairs for intersections
                if (LC.Count == 0)
                {
                    FindNewEvent(sb, sa, p, eq);
                }
                else
                {
                    Line sLow = LC[0];
                    Line sHigh = LC[0];
                    for (int i = 1; i < LC.Count; i++)
                    {
                        if (CompareLines(LC[i], sLow) < 0) sLow = LC[i];
                        if (CompareLines(LC[i], sHigh) > 0) sHigh = LC[i];
                    }

                    FindNewEvent(sb, sLow, p, eq);
                    FindNewEvent(sHigh, sa, p, eq);
                }
            }
        }

        private void AddEvent(SortedSet<Point> Q, Dictionary<Point, List<Line>> map, Point p, Line seg)
        {
            Point existing;
            if (Q.TryGetValue(p, out existing))
                p = existing;
            else
                Q.Add(p);

            if (!map.ContainsKey(p))
                map[p] = new List<Line>();
            map[p].Add(seg);
        }

        private double GetY(Line s, double x)
        {
            if (Math.Abs(s.End.X - s.Start.X) <= 1e-9)
            {
                if (curY < s.Start.Y) return s.Start.Y;
                if (curY > s.End.Y) return s.End.Y;
                return curY;
            }
            return s.Start.Y + (s.End.Y - s.Start.Y) * (x - s.Start.X) / (s.End.X - s.Start.X);
        }

        private double GetSlope(Line s)
        {
            if (Math.Abs(s.End.X - s.Start.X) <= 1e-9)
                return double.PositiveInfinity;
            return (s.End.Y - s.Start.Y) / (s.End.X - s.Start.X);
        }

        private int ComparePoints(Point a, Point b)
        {
            if (Math.Abs(a.X - b.X) > 1e-9)
                return a.X.CompareTo(b.X);
            if (Math.Abs(a.Y - b.Y) > 1e-9)
                return a.Y.CompareTo(b.Y);
            return 0;
        }

        private int CompareLines(Line a, Line b)
        {
            if (ReferenceEquals(a, b)) return 0;
            if (ReferenceEquals(a, minLine) || ReferenceEquals(b, maxLine)) return -1;
            if (ReferenceEquals(a, maxLine) || ReferenceEquals(b, minLine)) return 1;

            double ya = GetY(a, curX);
            double yb = GetY(b, curX);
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

        private bool PointOnLine(Point p, Line s)
        {
            return HelperMethods.PointOnRay(p, s.Start, s.End) && HelperMethods.PointOnRay(p, s.End, s.Start);
        }

        private Point GetIntersection(Line s1, Line s2)
        {
            // stage 1: quick bounding box rejection
            if (Math.Max(s1.Start.X, s1.End.X) < Math.Min(s2.Start.X, s2.End.X) - 1e-9 ||
                Math.Max(s2.Start.X, s2.End.X) < Math.Min(s1.Start.X, s1.End.X) - 1e-9 ||
                Math.Max(s1.Start.Y, s1.End.Y) < Math.Min(s2.Start.Y, s2.End.Y) - 1e-9 ||
                Math.Max(s2.Start.Y, s2.End.Y) < Math.Min(s1.Start.Y, s1.End.Y) - 1e-9)
                return null;

            // stage 2: cross product / turn test
            Enums.TurnType t1 = HelperMethods.CheckTurn(s1, s2.Start);
            Enums.TurnType t2 = HelperMethods.CheckTurn(s1, s2.End);
            Enums.TurnType t3 = HelperMethods.CheckTurn(s2, s1.Start);
            Enums.TurnType t4 = HelperMethods.CheckTurn(s2, s1.End);

            if ((t1 == t2 && t1 != Enums.TurnType.Colinear) ||
                (t3 == t4 && t3 != Enums.TurnType.Colinear))
                return null;

            double x1 = s1.Start.X, y1 = s1.Start.Y, x2 = s1.End.X, y2 = s1.End.Y;
            double x3 = s2.Start.X, y3 = s2.Start.Y, x4 = s2.End.X, y4 = s2.End.Y;

            double t7t = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);
            if (Math.Abs(t7t) <= 1e-9)
                return null;

            double t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / t7t;
            return new Point(x1 + t * (x2 - x1), y1 + t * (y2 - y1));
        }

        private void FindNewEvent(Line s1, Line s2, Point p, SortedSet<Point> Q)
        {
            if (s1 == null || s2 == null)
                return;

            Point inter = GetIntersection(s1, s2);
            if (inter == null)
                return;

            if (inter.X > p.X + 1e-9 || (Math.Abs(inter.X - p.X) <= 1e-9 && inter.Y > p.Y + 1e-9))
                Q.Add(inter);
        }

        public override string ToString()
        {
            return "Sweep Line";
        }
    }
}
