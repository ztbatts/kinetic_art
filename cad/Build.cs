// Builds the half-scale, two-axis printed pendulum in SolidWorks 2019. Run build.ps1.
// Sizes come from dimensions.txt. A string argument below is either a number in mm or the
// name of a variable there; named ones become equations in the assembly, so the model
// stays adjustable. Every part is modelled as it sits on the print bed: the Front plane
// is the bed and +Z is up, so nothing needs supports.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

static class P  // fixed sizes, mm
{
    public const double Bore = 8, Od = 22, Width = 7;     // 608 bearing
    public const double LipHole = 17;    // clears the inner ring, still backs the outer ring
    public const double Hub = 11;        // touches only the inner ring
    public const double Screw = 3.4, NutFlats = 5.7, NutDepth = 2.6;
    public const double Flange = 3.5, Cap = 4, Spacer = 3;
    // Bracket: pivot at the origin, table top at y = -Rise
    public const double Rise = 35, Plate = 5, HouseLip = 1.5, HouseOd = 30;
}

public static partial class Build
{
    static ISldWorks app;
    static IModelDoc2 doc;
    static string dir;
    static readonly List<string> log = new List<string>();
    const double mm = 1e-3;
    static readonly string[] Prints = { "fit_test", "axle_long", "axle_short", "spacer_inner", "spacer_outer",
                                        "cap", "link_2", "link_3", "bracket" };

    // Equations in order, their values, and the dimensions they drive.
    static readonly List<string> equations = new List<string>();
    static readonly Dictionary<string, double> V = new Dictionary<string, double>();
    static readonly List<string[]> drives = new List<string[]>();  // part, dimension, variable

    // mode: "build", "test" (build, then try other sizes without saving them) or
    // "export" (only rewrite stl/ and step/ from the parts as they are now).
    public static string Go(string folder, string sizes, string mode)
    {
        dir = folder;
        foreach (string d in new[] { "stl", "step", "images" }) Directory.CreateDirectory(Path.Combine(dir, d));
        app = (ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
        app.Visible = true;
        for (int i = 0; i < 90 && !app.StartupProcessCompleted; i++) System.Threading.Thread.Sleep(1000);

        int stl = (int)swUserPreferenceIntegerValue_e.swSTLQuality, quality = app.GetUserPreferenceIntegerValue(stl);
        int turn = (int)swUserPreferenceDoubleValue_e.swSTLAngleTolerance, gap = (int)swUserPreferenceDoubleValue_e.swSTLDeviation;
        int ask = (int)swUserPreferenceToggle_e.swInputDimValOnCreate;
        double oldTurn = app.GetUserPreferenceDoubleValue(turn), oldGap = app.GetUserPreferenceDoubleValue(gap);
        bool oldAsk = app.GetUserPreferenceToggle(ask);
        app.SetUserPreferenceIntegerValue(stl, (int)swSTLQuality_e.swSTLQuality_Custom);
        app.SetUserPreferenceDoubleValue(turn, 3 * Math.PI / 180);  // "Fine" is 10 degrees: too coarse for a press fit
        app.SetUserPreferenceDoubleValue(gap, 0.005 * mm);
        app.SetUserPreferenceToggle(ask, false);
        try
        {
            if (mode != "export")
            {
                CloseOurs();
                Evaluate(sizes);
                FitTest(); Axle("axle_long", 2 * P.Width + P.Spacer - 0.5); Axle("axle_short", P.Width - 0.5);
                Ring("spacer_inner", P.Hub, 8.4, P.Spacer); Ring("spacer_outer", 21.8, 19, P.Spacer);
                NutCap(); Link2(); Link3(); Bracket(); Bearing();
                Screw(30); Screw(20); Nut();
                Assemble();
                if (mode == "test") Trials();
            }
            if (mode != "test") Export();
        }
        catch (Exception e) { log.Add("FAILED " + e); }
        finally  // leave the user's settings as they were
        {
            app.SetUserPreferenceDoubleValue(turn, oldTurn);
            app.SetUserPreferenceDoubleValue(gap, oldGap);
            app.SetUserPreferenceIntegerValue(stl, quality);
            app.SetUserPreferenceToggle(ask, oldAsk);
        }
        return string.Join("\n", log.ToArray());
    }

    // Our files are about to be replaced, and SolidWorks allows one open file per name.
    static void CloseOurs()
    {
        app.CloseDoc("two_axis_pendulum.SLDASM");
        foreach (string p in Prints) app.CloseDoc(p + ".SLDPRT");
        foreach (string p in new[] { "bearing_608", "screw_m3x30", "screw_m3x20", "nut_m3" }) app.CloseDoc(p + ".SLDPRT");
    }

    // Let SolidWorks itself work out the variables, in a scratch part.
    static void Evaluate(string sizes)
    {
        foreach (string raw in File.ReadAllLines(sizes))
        {
            string line = raw.Split('\'')[0].Trim();
            if (line != "") equations.Add(line);
        }
        New();
        IEquationMgr q = doc.GetEquationMgr();
        foreach (string e in equations)
        {
            int i = q.Add2(-1, e, true);
            if (i < 0) throw new Exception("bad equation: " + e);
            V[e.Split('"')[1]] = q.get_Value(i);
        }
        app.CloseDoc(doc.GetTitle());
    }

    static double N(string s)
    {
        if (s.StartsWith("-")) return -N(s.Substring(1));
        double x;
        return double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out x) ? x : V[s];
    }

    static string S(double x) { return x.ToString("R", CultureInfo.InvariantCulture); }
    static bool Named(string s) { return V.ContainsKey(s.TrimStart('-')); }

    // --- parts ---------------------------------------------------------------

    static void FitTest()
    {
        New("fit_test");
        Box("Plate", "-42", "-15", "42", "15", "0", "8");
        double v = 84 * 30 * 8;
        double[] d = { 22.0, 22.1, 22.2 };
        for (int i = 0; i < 3; i++)
        {
            double x = 27 * (i - 1);
            Cut("Pocket " + S(d[i]), S(x), S(d[i]), "1", "7");
            Cut("Lip " + S(d[i]), S(x), S(P.LipHole), "0", "1");
            Cut("Lead-in " + S(d[i]), S(x), S(d[i] + 0.6), "7.6", "0.4");
            v -= Area(d[i]) * 6.6 + Area(P.LipHole) + Area(d[i] + 0.6) * 0.4;
            for (int k = 0; k <= i; k++)  // one, two or three dots
            {
                Sketch("Front Plane"); Circle(S(x + 11.5 - 3 * k), "1.6", 2, 12.7);
                End("Dot " + (i + 1) + (k + 1), true, "7", "1");
                v -= Area(1.6);
            }
        }
        Finish(v);
    }

    static void Axle(string name, double body)
    {
        New(name);
        Disc("Flange", "0", S(P.Hub), "0", S(P.Flange));
        Disc("Axle", "0", "pin_dia", S(P.Flange), S(body));
        Cut("Screw hole", "0", S(P.Screw), "0", S(P.Flange + body));
        Finish((Area(P.Hub) - Area(P.Screw)) * P.Flange + (Area(N("pin_dia")) - Area(P.Screw)) * body);
    }

    static void Ring(string name, double od, double id, double h)
    {
        New(name);
        Disc("Ring", "0", S(od), "0", S(h)); Cut("Hole", "0", S(id), "0", S(h));
        Finish((Area(od) - Area(id)) * h);
    }

    static double[][] Hex(double flats)
    {
        double r = flats / Math.Sqrt(3);
        double[][] pts = new double[6][];
        for (int i = 0; i < 6; i++) pts[i] = new[] { r * Math.Cos(i * Math.PI / 3), r * Math.Sin(i * Math.PI / 3) };
        return pts;
    }

    static double HexArea(double flats) { return Math.Sqrt(3) / 2 * flats * flats; }

    static void NutCap()
    {
        New("cap");
        double floor = P.Cap - P.NutDepth;
        Disc("Cap", "0", S(P.Hub), "0", S(P.Cap));
        Sketch("Front Plane"); Poly(Hex(P.NutFlats), 2); End("Nut trap", true, S(floor), S(P.NutDepth));
        Cut("Screw hole", "0", S(P.Screw), "0", S(floor));
        Finish(Area(P.Hub) * P.Cap - HexArea(P.NutFlats) * P.NutDepth - Area(P.Screw) * floor);
    }

    // Joint 1 is at the origin, joint 2 at +X and the counterweight at -X.
    static void Link2()
    {
        New("link_2");
        double t = N("thick"), arm = N("cw_arm"), length = N("link2_length");
        Box("Bar", "-cw_arm", "-bar_half", "link2_length", "bar_half", "0", "thick");
        Disc("Joint 2 boss", "link2_length", "boss", "0", "thick");
        Disc("Counterweight", "-cw_arm", "boss", "0", "cw_height");
        double v = t * ((arm + length) * N("bar") + 2 * EndArea()) + (N("cw_height") - t) * Area(N("boss"));
        v -= Pocket("Joint 2", "link2_length", "pocket_depth", "lead_from");
        v -= Pocket("Counterweight", "-cw_arm", "cw_depth", "cw_lead_from");
        v -= PinHole("Joint 1", "0");
        Finish(v);
    }

    static void Link3()
    {
        New("link_3");
        Box("Bar", "-link3_half", "-bar_half", "link3_half", "bar_half", "0", "thick");
        Disc("Tail", "-link3_half", "boss", "0", "thick");
        Disc("Head", "link3_half", "boss", "0", "thick");
        double v = N("thick") * (2 * N("link3_half") * N("bar") + 2 * EndArea());
        v -= Pocket("Tail", "-link3_half", "pocket_depth", "lead_from");
        v -= Pocket("Head", "link3_half", "pocket_depth", "lead_from");
        string[] at = { "0", "pin_step", "pin_2", "pin_3" };
        for (int i = 0; i < 4; i++) v -= PinHole("Pin " + i, at[i]);
        Finish(v);
    }

    static void Bracket()
    {
        New("bracket");
        const double w = 45, depth = 70, tongue = 8, rib = 6, up = 30, back = 45;
        double top = -P.Rise + tongue, house = 2 * P.Width + P.Spacer;
        Box("Plate", S(-w), S(-P.Rise - 25), S(w), "20", "0", S(P.Plate));
        Box("Tongue", S(-w), S(-P.Rise), S(w), S(top), S(P.Plate), S(depth - P.Plate));
        double v = 2 * w * (P.Rise + 45) * P.Plate + 2 * w * tongue * (depth - P.Plate);
        Disc("Housing", "0", S(P.HouseOd), S(P.Plate), S(P.HouseLip + house - P.Plate));
        v += Area(P.HouseOd) * (P.HouseLip + house - P.Plate);
        foreach (int side in new[] { -1, 1 })
        {
            Sketch("Right Plane");
            Poly(new[] { new[] { top, P.Plate }, new[] { top + up, P.Plate }, new[] { top, P.Plate + back } }, 0);
            End(side < 0 ? "Rib left" : "Rib right", false, S(side < 0 ? -w : w - rib), S(rib));
            v += rib * up * back / 2;
        }
        Cut("Bearings", "0", "pocket", S(P.HouseLip), S(house));
        Cut("Lip", "0", S(P.LipHole), "0", S(P.HouseLip));
        Cut("Lead-in", "0", "lead_dia", S(P.HouseLip + house - 0.4), "0.4");
        v -= Area(N("pocket")) * (house - 0.4) + Area(P.LipHole) * P.HouseLip + Area(N("lead_dia")) * 0.4;
        foreach (int side in new[] { -1, 1 })  // to screw it down instead of clamping
        {
            Sketch("Top Plane"); Circle(S(side * 28), "5", 1, 55);
            End("Screw hole " + (side < 0 ? "left" : "right"), true, S(-P.Rise), S(tongue));
            v -= Area(5) * tongue;
        }
        Finish(v);
    }

    static void Bearing()  // bought, for the assembly only
    {
        New("bearing_608");
        double v = (Area(P.Od) - Area(P.Bore)) * P.Width;
        Disc("Bearing", "0", S(P.Od), "0", S(P.Width)); Cut("Bore", "0", S(P.Bore), "0", S(P.Width));
        density = N("bearing_mass") / v * 1e6;
        Finish(v);
    }

    static void Screw(double length)
    {
        New("screw_m3x" + length);
        Disc("Shank", "0", "3", "0", S(length)); Disc("Head", "0", "5.5", S(length), "3");
        density = 7850;
        Finish(Area(3) * length + Area(5.5) * 3);
    }

    static void Nut()
    {
        New("nut_m3");
        Sketch("Front Plane"); Poly(Hex(5.5), 2); End("Nut", false, "0", "2.4");
        Cut("Thread", "0", "3", "0", "2.4");
        density = 7850;
        Finish((HexArea(5.5) - Area(3)) * 2.4);
    }

    // --- features ------------------------------------------------------------

    static double Area(double d) { return Math.PI * d * d / 4; }

    // Area of a boss beyond the end of its bar.
    static double EndArea()
    {
        double r = N("boss") / 2, h = N("bar") / 2;
        return Area(2 * r) - h * Math.Sqrt(r * r - h * h) - r * r * Math.Asin(h / r);
    }

    // Bearing pocket open at the top, with a lip below and a lead-in. Returns its volume.
    static double Pocket(string name, string x, string depth, string leadFrom)
    {
        Cut(name + " pocket", x, "pocket", "lip", depth);
        Cut(name + " lip", x, "lip_hole", "0", "lip");
        Cut(name + " lead-in", x, "lead_dia", leadFrom, "0.4");
        return Area(N("pocket")) * (N(depth) - 0.4) + Area(N("lip_hole")) * N("lip") + Area(N("lead_dia")) * 0.4;
    }

    static double PinHole(string name, string x)
    {
        Cut(name + " hole", x, "screw", "0", "screw_depth");
        Cut(name + " screw head", x, "head", "screw_depth", "head_depth");
        return Area(N("screw")) * N("screw_depth") + Area(N("head")) * N("head_depth");
    }

    static void Disc(string name, string x, string dia, string from, string depth)
    { Sketch("Front Plane"); Circle(x, dia, 2, 0); End(name, false, from, depth); }

    static void Cut(string name, string x, string dia, string from, string depth)
    { Sketch("Front Plane"); Circle(x, dia, 2, 0); End(name, true, from, depth); }

    static readonly List<KeyValuePair<IDimension, string>> pending = new List<KeyValuePair<IDimension, string>>();

    // Remember that the dimension just made follows a variable.
    static void Drive(object display, string value)
    {
        IDisplayDimension d = display as IDisplayDimension;
        if (d == null) throw new Exception("could not dimension " + value);
        IDimension dim = (IDimension)d.GetDimension2(0);
        if (Math.Abs(dim.SystemValue - Math.Abs(N(value)) * mm) > 1e-9)
            throw new Exception(dim.FullName + " is " + dim.SystemValue + ", not " + value);
        if (Named(value)) pending.Add(new KeyValuePair<IDimension, string>(dim, value.TrimStart('-')));
    }

    static void Box(string name, string x0, string y0, string x1, string y1, string from, string depth)
    {
        Sketch("Front Plane");
        object[] lines = (object[])doc.SketchManager.CreateCornerRectangle(N(x0) * mm, N(y0) * mm, 0, N(x1) * mm, N(y1) * mm, 0);
        doc.SketchManager.AddToDB = false;
        if (Named(x0) || Named(y0) || Named(x1) || Named(y1))
            foreach (ISketchLine line in lines)
            {
                ISketchPoint a = (ISketchPoint)line.GetStartPoint2(), b = (ISketchPoint)line.GetEndPoint2();
                if (((ISketchSegment)line).ConstructionGeometry) continue;
                bool upright = Math.Abs(a.X - b.X) < 1e-9;
                string value = upright ? (Math.Abs(a.X / mm - N(x0)) < 1e-6 ? x0 : x1) : (Math.Abs(a.Y / mm - N(y0)) < 1e-6 ? y0 : y1);
                doc.ClearSelection2(true);
                ((ISketchSegment)line).Select4(false, null);
                Origin(true);
                Drive(upright ? doc.AddHorizontalDimension2(a.X / 2, 0.03, 0) : doc.AddVerticalDimension2(0.03, a.Y / 2, 0), value);
            }
        End(name, false, from, depth);
    }

    static void Origin(bool append)
    { if (!doc.Extension.SelectByID2("Point1@Origin", "EXTSKETCHPOINT", 0, 0, 0, append, 0, null, 0)) throw new Exception("no origin"); }

    // A circle at (x, b): b is y on the Front plane (normal 2) or z on the Top plane (normal 1).
    static void Circle(string x, string dia, int normal, double b)
    {
        double[] c = At(N(x), b, normal);
        ISketchArc arc = (ISketchArc)doc.SketchManager.CreateCircleByRadius(c[0], c[1], 0, N(dia) / 2 * mm);
        if (arc == null) throw new Exception("circle");
        doc.SketchManager.AddToDB = false;
        if (!Named(x) && !Named(dia)) return;
        ISketchPoint centre = (ISketchPoint)arc.GetCenterPoint2();
        doc.ClearSelection2(true);
        ((ISketchSegment)arc).Select4(false, null);
        Drive(doc.AddDimension2(c[0] + 0.02, 0.02, 0), dia);
        doc.ClearSelection2(true);
        centre.Select4(false, null); Origin(true);
        if (N(x) == 0) { doc.SketchAddConstraints("sgCOINCIDENT"); return; }
        doc.SketchAddConstraints("sgHORIZPOINTS2D");
        doc.ClearSelection2(true);
        centre.Select4(false, null); Origin(true);
        Drive(doc.AddHorizontalDimension2(c[0] / 2, -0.03, 0), x);
    }

    static void Sketch(string on)
    {
        doc.ClearSelection2(true);
        if (!doc.Extension.SelectByID2(on, "PLANE", 0, 0, 0, false, 0, null, 0)) throw new Exception("no plane " + on);
        doc.SketchManager.InsertSketch(true);
        doc.SketchManager.AddToDB = true;
    }

    // (a, b) are the model coordinates left when axis `normal` is dropped: x=0, y=1, z=2.
    static double[] At(double a, double b, int normal)
    {
        double[] m = normal == 2 ? new[] { a, b, 0 } : normal == 1 ? new[] { a, 0, b } : new[] { 0, a, b };
        for (int i = 0; i < 3; i++) m[i] *= mm;
        IMathUtility u = (IMathUtility)app.GetMathUtility();
        IMathPoint p = (IMathPoint)u.CreatePoint(m);
        p = (IMathPoint)p.MultiplyTransform(((ISketch)doc.GetActiveSketch2()).ModelToSketchTransform);
        return (double[])p.ArrayData;
    }

    static void Poly(double[][] pts, int normal)
    {
        for (int i = 0; i < pts.Length; i++)
        {
            double[] p = At(pts[i][0], pts[i][1], normal);
            double[] n = pts[(i + 1) % pts.Length]; double[] q = At(n[0], n[1], normal);
            if (doc.SketchManager.CreateLine(p[0], p[1], 0, q[0], q[1], 0) == null) throw new Exception("line");
        }
    }

    // Extrude or cut the open sketch, starting `from` along the plane's normal.
    static void End(string name, bool cut, string from, string depth)
    {
        doc.SketchManager.AddToDB = false;
        doc.ClearSelection2(true);
        ISketch sketch = (ISketch)doc.GetActiveSketch2();
        if (sketch.GetConstrainedStatus() != (int)swConstrainedStatus_e.swFullyConstrained)
        {
            doc.Extension.SelectByID2("Point1@Origin", "EXTSKETCHPOINT", 0, 0, 0, false, 6, null, 0);
            doc.SketchManager.FullyDefineSketch(true, true, 1023, true, 1, null, 1, null, 1, 0);
        }
        if (sketch.GetConstrainedStatus() != (int)swConstrainedStatus_e.swFullyConstrained) loose.Add(name);
        double start = N(from) * mm, d = N(depth) * mm;
        IFeature f;
        if (cut)
            f = doc.FeatureManager.FeatureCut4(true, false, true, 0, 0, d, 0, false, false, false, false, 0, 0,
                false, false, false, false, false, true, true, true, true, false, 3, Math.Abs(start), start < 0, false);
        else
            f = doc.FeatureManager.FeatureExtrusion3(true, false, false, 0, 0, d, 0, false, false, false, false, 0, 0,
                false, false, false, false, true, true, true, 3, Math.Abs(start), start < 0);
        if (f == null) throw new Exception("feature " + name + " failed");
        f.Name = name;
        ((IFeature)f.GetFirstSubFeature()).Name = name + " sketch";
        foreach (KeyValuePair<IDimension, string> p in pending) Record(p.Key, p.Value);
        pending.Clear();
        if (Named(depth)) Record((IDimension)doc.Parameter("D1@" + name), depth);
        if (Named(from)) Record((IDimension)doc.Parameter("D19@" + name), from);
    }

    static void Record(IDimension d, string value)
    {
        if (d == null || Math.Abs(d.SystemValue - N(value) * mm) > 1e-9) throw new Exception("dimension for " + value);
        string[] full = d.FullName.Split('@');
        drives.Add(new[] { part, full[0] + "@" + full[1], value });
    }

    // --- documents -----------------------------------------------------------

    static readonly List<string> loose = new List<string>();
    static string part;
    static double density;

    static void New(string name = "scratch")
    {
        part = name;
        density = N0("print_density", 1) * 1000;
        loose.Clear();
        doc = (IModelDoc2)app.NewDocument(app.GetUserPreferenceStringValue(
            (int)swUserPreferenceStringValue_e.swDefaultTemplatePart), 0, 0, 0);
        if (doc == null) throw new Exception("no part template");
    }

    static double N0(string name, double otherwise) { return V.ContainsKey(name) ? V[name] : otherwise; }

    static void Finish(double expected)
    {
        doc.ForceRebuild3(false);
        doc.Extension.SetUserPreferenceDouble((int)swUserPreferenceDoubleValue_e.swMaterialPropertyDensity, 0, density);
        double[] rgb = part == "bracket" ? new[] { 0.55, 0.42, 0.32 } : part == "link_2" ? new[] { 0.72, 0.47, 0.30 }
            : part == "link_3" ? new[] { 0.90, 0.75, 0.55 } : Array.IndexOf(Prints, part) >= 0 ? new[] { 0.85, 0.48, 0.22 }
            : new[] { 0.72, 0.74, 0.77 };
        doc.MaterialPropertyValues = new[] { rgb[0], rgb[1], rgb[2], 1.0, 1.0, 0.2, 0.3, 0, 0 };
        int status;
        double[] m = (double[])doc.Extension.GetMassProperties2(1, out status, false);  // centre x y z, volume, area, mass
        double[] b = (double[])((IPartDoc)doc).GetPartBox(true);
        int bodies = ((object[])((IPartDoc)doc).GetBodies2((int)swBodyType_e.swSolidBody, false)).Length;
        double v = m[3] * 1e9;
        log.Add(string.Format("{0,-13} {1,8:0} mm3 (expected {2,8:0}) {3} bodies={4} {5,5:0.0} g  size {6:0.0} x {7:0.0} x {8:0.0}{9}",
            part, v, expected, Math.Abs(v - expected) < 1e-3 * expected ? "OK " : "BAD", bodies, m[5] * 1e3,
            (b[3] - b[0]) * 1e3, (b[4] - b[1]) * 1e3, (b[5] - b[2]) * 1e3,
            loose.Count > 0 ? "  loose sketches: " + string.Join(", ", loose.ToArray()) : ""));
        doc.ShowNamedView2("*Isometric", 7);
        doc.ViewZoomtofit2();
        Save(Path.Combine(dir, part + ".SLDPRT"));
        app.CloseDoc(doc.GetTitle());
    }

    static void Save(string path)
    {
        int err = 0, warn = 0;
        if (!doc.Extension.SaveAs(path, 0, (int)swSaveAsOptions_e.swSaveAsOptions_Silent, null, ref err, ref warn))
            log.Add("could not save " + path + " error " + err);
    }

    static void Export()
    {
        int err = 0, warn = 0;
        foreach (string p in Prints)
        {
            string file = Path.Combine(dir, p + ".SLDPRT");
            bool open = app.GetOpenDocumentByName(file) != null;
            doc = (IModelDoc2)app.OpenDoc6(file, 1, 1, "", ref err, ref warn);
            if (doc == null) throw new Exception("cannot open " + p);
            int e = 0;
            app.ActivateDoc3(p + ".SLDPRT", true, 1, ref e);
            Save(Path.Combine(dir, "stl", p + ".stl"));
            Save(Path.Combine(dir, "step", p + ".step"));
            if (!open) app.CloseDoc(p + ".SLDPRT");
        }
        log.Add("exported " + Prints.Length + " parts");
    }
}
