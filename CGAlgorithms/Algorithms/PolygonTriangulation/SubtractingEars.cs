using CGUtilities;
using System;
using System.Collections.Generic;

namespace CGAlgorithms.Algorithms.PolygonTriangulation
{
    class SubtractingEars : Algorithm
    {
        public override void Run(List<Point> points, List<Line> lines, List<Polygon> polygons,
            ref List<Point> outPoints, ref List<Line> outLines, ref List<Polygon> outPolygons)
        {
            if (outLines == null)
                outLines = new List<Line>();
            else
                outLines.Clear();

            if (polygons == null || polygons.Count == 0 || polygons[0].lines.Count <= 3)
                return;

            // Keep a counterclockwise copy of the boundary.
            List<Point> vertices = new List<Point>();
            double twiceSignedArea = 0;
            foreach (Line edge in polygons[0].lines)
            {
                vertices.Add(edge.Start);
                twiceSignedArea += HelperMethods.CrossProduct(edge.Start, edge.End);
            }
            if (twiceSignedArea < 0)
                vertices.Reverse();

            // Link each vertex to its two neighbors, including the first and last.
            int n = vertices.Count;
            int[] prev = new int[n];
            int[] next = new int[n];
            bool[] isEar = new bool[n];
            for (int i = 0; i < n; i++)
            {
                prev[i] = (i + n - 1) % n;
                next[i] = (i + 1) % n;
            }

            // Check all vertices only once. Each ear test takes O(n).
            for (int i = 0; i < n; i++)
                isEar[i] = IsEar(i, vertices, prev, next);

            int remaining = n;
            while (remaining > 3)
            {
                int ear = Array.IndexOf(isEar, true);
                if (ear == -1)
                {
                    // Avoid returning a partial triangulation for an invalid boundary.
                    outLines.Clear();
                    return;
                }

                int left = prev[ear];
                int right = next[ear];
                outLines.Add(new Line(vertices[left], vertices[right]));

                // Skip the ear in both directions.
                next[left] = right;
                prev[right] = left;
                isEar[ear] = false;
                remaining--;

                // Only these two vertices have new neighbors.
                isEar[left] = IsEar(left, vertices, prev, next);
                isEar[right] = IsEar(right, vertices, prev, next);
            }
        }

        private bool IsEar(int i, List<Point> vertices, int[] prev, int[] next)
        {
            Point a = vertices[prev[i]];
            Point b = vertices[i];
            Point c = vertices[next[i]];

            // A convex corner turns left in counterclockwise order.
            if (HelperMethods.CheckTurn(new Line(a, b), c) != Enums.TurnType.Left)
                return false;

            // Walk from just after C to just before A, skipping the triangle itself.
            int j = next[next[i]];
            while (j != prev[i])
            {
                if (HelperMethods.PointInTriangle(vertices[j], a, b, c) != Enums.PointInPolygon.Outside)
                    return false;

                j = next[j];
            }
            return true;
        }

        public override string ToString()
        {
            return "Subtracting Ears";
        }
    }
}
