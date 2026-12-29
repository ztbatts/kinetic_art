// Puts the parts together with mates and equations, checks it, and saves pictures.
// World: joint 1 at the origin, +Y up, and z = 0 is the bracket's front face. The links
// hang in front of it, at negative z. Two joints are free; everything else is locked to
// the part it is fastened to.
using System;
using System.Collections.Generic;
using System.IO;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public static partial class Build
{
    const int MaxWeights = 6;
    const double PoseA = -65, PoseB = -20;  // default angles of links 2 and 3 from +X
    static IMathUtility maths;
    static IModelDoc2 asm;
    static readonly Dictionary<string, IModelDoc2> parts = new Dictionary<string, IModelDoc2>();
    static readonly Dictionary<string, IComponent2> placed = new Dictionary<string, IComponent2>();
    static int badMates;

    static void Assemble()
    {
        maths = (IMathUtility)app.GetMathUtility();
        int err = 0, warn = 0;
        foreach (string p in new[] { "bracket", "bearing_608", "spacer_inner", "spacer_outer", "axle_long", "axle_short",
                                     "cap", "link_2", "link_3", "screw_m3x30", "screw_m3x20", "nut_m3" })
        {
            parts[p] = (IModelDoc2)app.OpenDoc6(Path.Combine(dir, p + ".SLDPRT"), 1, 1, "", ref err, ref warn);
            if (parts[p] == null) throw new Exception("cannot open " + p + " " + err);
        }
        doc = asm = (IModelDoc2)app.NewDocument(app.GetUserPreferenceStringValue(
            (int)swUserPreferenceStringValue_e.swDefaultTemplateAssembly), 0, 0, 0);
        if (asm == null) throw new Exception("no assembly template");
        List<string> all = new List<string> { "bracket", "bearing_608:front", "bearing_608:rear", "bearing_608:joint2",
            "spacer_inner", "spacer_outer", "axle_long", "cap:1", "screw_m3x30", "nut_m3:1", "link_2", "axle_short", "cap:2",
            "link_3", "screw_m3x20", "nut_m3:2" };
        for (int i = 1; i <= MaxWeights; i++) all.Add("bearing_608:w" + i);
        all.Add("bearing_608:tail"); all.Add("bearing_608:head");
        foreach (string p in all)
        {
            placed[p] = ((IAssemblyDoc)asm).AddComponent5(Path.Combine(dir, p.Split(':')[0] + ".SLDPRT"), 0, "", false, "", 0, 0, 0);
            if (placed[p] == null) throw new Exception("cannot add " + p);
        }
        asm.ClearSelection2(true);
        foreach (string p in all) if (p != "bracket") placed[p].Select4(true, null, false);
        ((IAssemblyDoc)asm).UnfixComponent();
        Pose(PoseA, PoseB);
        Mates();
        Equations();
        asm.ForceRebuild3(false);
        log.Add("assembly: " + placed.Count + " components, " + badMates + " failed mates, " + drives.Count + " driven dimensions");
        Report("default pose", PoseA, PoseB);
        asm.ClearSelection2(true);
        asm.ShowNamedView2("*Back", 6); Shoot("front");  // the viewer looks along +z
        asm.ShowNamedView2("*Right", 4); Shoot("side");
        asm.ShowNamedView2("*Back", 6);
        asm.ViewRotateminusy(); asm.ViewRotateminusy(); asm.ViewRotateminusx(); Shoot("angled");
        doc = asm;
        Save(Path.Combine(dir, "two_axis_pendulum.SLDASM"));
        Save(Path.Combine(dir, "step", "two_axis_pendulum.step"));
    }

    static void Shoot(string name)
    {
        asm.ViewZoomtofit2();
        asm.GraphicsRedraw2();
        asm.SaveBMP(Path.Combine(dir, "images", name + ".bmp"), 1400, 1000);
    }

    // --- mates ---------------------------------------------------------------

    // Points are on the face wanted, in the part's own coordinates (mm).
    static void Mates()
    {
        double thick = N("thick"), pocketR = N("pocket") / 2, floor = N("screw_depth"), pin = N("pin_2");
        double l2 = N("link2_length"), cw = -N("cw_arm"), end = N("link3_half");

        // Bearings and spacers, held by the bracket
        Stack("bearing_608:front", 11, "bracket", new[] { pocketR, 0, 6 }, "bracket", new[] { 9.5, 0, P.HouseLip }, 9.5);
        Stack("spacer_inner", 5.5, "bracket", new[] { pocketR, 0, 6 }, "bearing_608:front", new[] { 5.0, 0, P.Width }, 5);
        Stack("spacer_outer", 10.9, "bracket", new[] { pocketR, 0, 6 }, "bearing_608:front", new[] { 10.0, 0, P.Width }, 10);
        Stack("bearing_608:rear", 11, "bracket", new[] { pocketR, 0, 6 }, "spacer_outer", new[] { 10.0, 0, P.Spacer }, 10);

        // Joint 1: the axle turns in the bracket (free), and carries link 2
        Round("axle_long", new[] { N("pin_dia") / 2, 0, 10 }, "bracket", new[] { pocketR, 0, 6 }, false);
        Flat("axle_long", new[] { 5.0, 0, P.Flange }, "bearing_608:front", new[] { 5.0, 0, 0 });
        Round("link_2", new[] { P.Screw / 2, 0, 2 }, "axle_long", new[] { P.Screw / 2, 0, 5 }, true);
        Flat("link_2", new[] { 5.0, 0, 0 }, "axle_long", new[] { 5.0, 0, 0 });
        Fasten("axle_long", "cap:1", "bearing_608:rear", "screw_m3x30", "nut_m3:1", "link_2", 0, floor, 30);

        // Joint 2: a bearing in link 2, and an axle turning in it (free) that carries link 3
        Stack("bearing_608:joint2", 11, "link_2", new[] { l2 + pocketR, 0, 4 }, "link_2", new[] { l2 + 9.5, 0, N("lip") }, 9.5);
        Round("axle_short", new[] { N("pin_dia") / 2, 0, 6 }, "bearing_608:joint2", new[] { 11.0, 0, 3 }, false);
        Flat("axle_short", new[] { 5.0, 0, P.Flange }, "bearing_608:joint2", new[] { 5.0, 0, P.Width });
        Round("link_3", new[] { pin + P.Screw / 2, 0, 2 }, "axle_short", new[] { P.Screw / 2, 0, 5 }, true);
        Flat("link_3", new[] { pin + 5, 0, 0 }, "axle_short", new[] { 5.0, 0, 0 });
        Fasten("axle_short", "cap:2", "bearing_608:joint2", "screw_m3x20", "nut_m3:2", "link_3", pin, floor, 20);

        // Spare bearings as weights. Equations suppress the ones not in use.
        string under = "link_2";
        double[] seat = { cw - 9.5, 0, N("lip") };
        for (int i = 1; i <= MaxWeights; i++)
        {
            string w = "bearing_608:w" + i;
            Stack(w, 11, "link_2", new[] { cw - pocketR, 0, 4 }, under, seat, 9.5);
            under = w; seat = new[] { 9.5, 0, P.Width };
        }
        Stack("bearing_608:tail", 11, "link_3", new[] { -end - pocketR, 0, 4 }, "link_3", new[] { -end - 9.5, 0, N("lip") }, 9.5);
        Stack("bearing_608:head", 11, "link_3", new[] { end + pocketR, 0, 4 }, "link_3", new[] { end + 9.5, 0, N("lip") }, 9.5);
    }

    // Round part centred in a bore, not turning, with its underside on a seat.
    static void Stack(string name, double radius, string bore, double[] boreAt, string seat, double[] seatAt, double touch)
    {
        double z = name.StartsWith("spacer") ? 1.5 : 3;
        Round(name, new[] { radius, 0, z }, bore, boreAt, true);
        Flat(name, new[] { touch, 0, 0 }, seat, seatAt);
    }

    // The cap, screw and nut that clamp a link to its axle.
    static void Fasten(string axle, string cap, string bearing, string screw, string nut, string link, double pin, double floor, double length)
    {
        double[] hole = { P.Screw / 2, 0, 5 };
        Round(cap, new[] { P.Hub / 2, 0, 1 }, axle, hole, true);
        Flat(cap, new[] { 5.0, 0, 0 }, bearing, new[] { 5.0, 0, bearing.EndsWith("joint2") ? 0 : P.Width });
        Round(nut, new[] { 1.5, 0, 1 }, axle, hole, true);
        Flat(nut, new[] { 2.4, 0, 0 }, cap, new[] { 2.4, 0, P.Cap - P.NutDepth });
        Round(screw, new[] { 1.5, 0, 5 }, axle, hole, true);
        Flat(screw, new[] { 2.4, 0, length }, link, new[] { pin + 2.4, 0, floor });
    }

    static void Round(string a, double[] pa, string b, double[] pb, bool locked)
    { Mate(swMateType_e.swMateCONCENTRIC, a, pa, b, pb, true, locked); }

    static void Flat(string a, double[] pa, string b, double[] pb)
    { Mate(swMateType_e.swMateCOINCIDENT, a, pa, b, pb, false, false); }

    static void Mate(swMateType_e type, string a, double[] pa, string b, double[] pb, bool round, bool locked)
    {
        asm.ClearSelection2(true);
        ISelectionMgr sm = (ISelectionMgr)asm.SelectionManager;
        SelectData mark = sm.CreateSelectData();
        mark.Mark = 1;
        if (!((IEntity)FaceAt(a, pa, round)).Select4(true, mark) || !((IEntity)FaceAt(b, pb, round)).Select4(true, mark))
            throw new Exception("cannot select " + a + " / " + b);
        int error;
        object made = ((IAssemblyDoc)asm).AddMate5((int)type, (int)swMateAlign_e.swMateAlignCLOSEST, false, 0, 0, 0, 0, 0, 0, 0, 0,
            false, locked, 0, out error);
        if (made == null || error != (int)swAddMateError_e.swAddMateError_NoError)
        { badMates++; log.Add("  mate " + a + " / " + b + " " + type + ": " + (swAddMateError_e)error); return; }
        ((IFeature)made).Name = (round ? "Centre " : "Seat ") + a.Replace(':', ' ') + " in " + b.Replace(':', ' ');
    }

    static object FaceAt(string name, double[] at, bool round)
    {
        IPartDoc p = (IPartDoc)parts[name.Split(':')[0]];
        foreach (IBody2 body in (object[])p.GetBodies2((int)swBodyType_e.swSolidBody, false))
            foreach (IFace2 face in (object[])body.GetFaces())
            {
                ISurface s = (ISurface)face.GetSurface();
                if (round ? !s.IsCylinder() : !s.IsPlane()) continue;
                if (!round && Math.Abs(Math.Abs(((double[])face.Normal)[2]) - 1) > 1e-6) continue;
                double[] q = (double[])face.GetClosestPointOn(at[0] * mm, at[1] * mm, at[2] * mm);
                double d = 0;
                for (int i = 0; i < 3; i++) d += (q[i] - at[i] * mm) * (q[i] - at[i] * mm);
                if (d < 1e-12) return placed[name].GetCorresponding(face);
            }
        throw new Exception("no face on " + name + " at " + at[0] + "," + at[1] + "," + at[2]);
    }

    // --- equations -----------------------------------------------------------

    static void Equations()
    {
        IEquationMgr q = asm.GetEquationMgr();
        List<string> all = new List<string>(equations);
        foreach (string[] d in drives)
            if (parts.ContainsKey(d[0])) all.Add("\"" + d[1] + "@" + d[0] + "<1>.Part\" = \"" + d[2] + "\"");
        for (int i = 1; i <= MaxWeights; i++) all.Add(Show("bearing_608:w" + i, "cw_bearings", i));
        all.Add(Show("bearing_608:tail", "ballast_bearings", 1));
        all.Add(Show("bearing_608:head", "ballast_bearings", 2));
        foreach (string e in all)
            if (q.Add2(-1, e, false) < 0) throw new Exception("assembly refused " + e);
        q.EvaluateAll();
    }

    static string Show(string name, string count, int atLeast)
    {
        return "\"" + placed[name].Name2 + ".Part\" = iif(\"" + count + "\" >= " + atLeast + ", \"unsuppressed\", \"suppressed\")";
    }

    static void Set(string name, double value)
    {
        IEquationMgr q = asm.GetEquationMgr();
        for (int i = 0; i < q.GetCount(); i++)
            if (q.get_GlobalVariable(i) && q.get_Equation(i).Split('"')[1] == name)
            {
                q.set_Equation(i, "\"" + name + "\" = " + S(value));
                q.EvaluateAll();
                asm.ForceRebuild3(false); asm.ForceRebuild3(false);
                for (int j = 0; j < q.GetCount(); j++) if (q.get_GlobalVariable(j)) V[q.get_Equation(j).Split('"')[1]] = q.get_Value(j);
                return;
            }
        throw new Exception("no variable " + name);
    }

    // --- checks --------------------------------------------------------------

    static double[] T(string name) { return (double[])placed[name].Transform2.ArrayData; }
    static double Angle(string name) { double[] t = T(name); return Math.Atan2(t[1], t[0]) * 180 / Math.PI; }

    // Is the assembly where it should be, clash-free, and balanced as asked?
    static void Report(string what, double a, double b)
    {
        double r = a * Math.PI / 180, l2 = N("link2_length"), worst = 0;
        double[] j = T("bearing_608:joint2"), one = T("link_2");
        worst = Math.Max(Math.Abs(j[9] / mm - l2 * Math.Cos(r)), Math.Abs(j[10] / mm - l2 * Math.Sin(r)));
        worst = Math.Max(worst, Math.Max(Math.Abs(one[9]), Math.Abs(one[10])) / mm);
        double turn = Math.Max(Math.Abs(Angle("link_2") - a), Math.Abs(Angle("link_3") - b));
        int weights = 0;
        for (int i = 1; i <= MaxWeights; i++) if (!placed["bearing_608:w" + i].IsSuppressed()) weights++;

        // Independent of the balance equations: SolidWorks' own mass and centre of link 2.
        int status;
        double[] m = (double[])parts["link_2"].Extension.GetMassProperties2(1, out status, false);
        double[] m3 = (double[])parts["link_3"].Extension.GetMassProperties2(1, out status, false);
        double net = m[0] * m[5] * 1e6 + (N("joint2_mass") + m3[5] * 1e3 + N("ballast_bearings") * N("bearing_mass")) * l2
                     - weights * N("bearing_mass") * N("cw_arm");
        double loaded = N("loaded_moment");
        log.Add(string.Format("{0}: position error {1:0.0000} mm, {2:0.0000} deg; {3} clashes; {4} weights; arm {5:0.0} mm; "
            + "balance {6:0.00000} (asked {7}); link 3 {8:0.00} g", what, worst, turn, Clashes(), weights, N("cw_arm"),
            1 - net / loaded, N("counterbalance"), m3[5] * 1e3));
    }

    static void Trials()
    {
        // Both joints turn, and nothing else moves
        int clashes = 0, poses = 0; double worst = 0;
        foreach (double a in new double[] { -90, -50, 0, 60, 90 })
            foreach (double b in new double[] { 0, 90, 180, 270 })
            {
                Pose(a, a + b);
                asm.EditRebuild3();
                double r = a * Math.PI / 180; double[] j = T("bearing_608:joint2");
                worst = Math.Max(worst, Math.Abs(j[9] / mm - N("link2_length") * Math.Cos(r)) + Math.Abs(j[10] / mm - N("link2_length") * Math.Sin(r)));
                worst = Math.Max(worst, Math.Abs(Math.Sin((Angle("link_3") - a - b) * Math.PI / 180)));
                clashes += Clashes(); poses++;
            }
        log.Add(string.Format("{0} poses: {1} clashes, worst position error {2:0.0000}", poses, clashes, worst));
        Pose(PoseA, PoseB); asm.EditRebuild3();
        foreach (string c in placed.Keys)  // 3 = fully constrained, 2 = can still move
            if (!placed[c].IsSuppressed() && c != "bracket") log.Add("  " + c + " constraint status " + placed[c].GetConstrainedStatus());
        double[] was = T("link_2");
        Nudge("link_2", 10, 0, 0); Nudge("link_2", 0, 0, 10);
        double[] now = T("link_2");
        log.Add(string.Format("link 2 pulled 10 mm off its joint returns to within {0:0.0000} mm", Math.Max(Math.Abs(now[9] - was[9]), Math.Abs(now[11] - was[11])) / mm));

        // Other sizes, changed the way a user would
        Set("counterbalance", 1); Report("counterbalance 1", Angle("link_2"), Angle("link_3"));
        Set("counterbalance", 0.5); Report("counterbalance 0.5", Angle("link_2"), Angle("link_3"));
        Set("counterbalance", 0.9); Set("cw_bearings", 6); Set("link2_length", 184); Report("184 mm, 6 weights", Angle("link_2"), Angle("link_3"));
        Set("link3_length", 120); Set("ballast_bearings", 2); Set("thick", 10); Report("short thick link 3, ballast", Angle("link_2"), Angle("link_3"));
        Shoot("trial");
    }

    static void Nudge(string name, double x, double y, double z)
    {
        double[] t = T(name);
        t[9] += x * mm; t[10] += y * mm; t[11] += z * mm;
        placed[name].Transform2 = (MathTransform)maths.CreateTransform(t);
        asm.EditRebuild3();
    }

    // Set every part where links at angles a and b (degrees from +X) would carry it.
    static void Pose(double a, double b)
    {
        double back2 = P.HouseLip - P.Flange, front2 = back2 - N("thick"), back3 = front2 - P.Flange - (N("lip") + P.Width - N("thick"));
        double seat2 = back2 - N("lip"), pin = N("pin_2"), floor = N("screw_depth"), h = P.HouseLip;
        double jx = N("link2_length") * Math.Cos(a * Math.PI / 180), jy = N("link2_length") * Math.Sin(a * Math.PI / 180);
        Put("bracket", 0, 0, 0, 0, false, 0);
        Put("bearing_608:front", 0, 0, h, 0, false, 0);
        Put("spacer_inner", 0, 0, h + P.Width, 0, false, 0);
        Put("spacer_outer", 0, 0, h + P.Width, 0, false, 0);
        Put("bearing_608:rear", 0, 0, h + P.Width + P.Spacer, 0, false, 0);
        double cap = h + 2 * P.Width + P.Spacer;
        Put("axle_long", 0, 0, back2, a, false, 0);
        Put("cap:1", 0, 0, cap, a, false, 0);
        Put("nut_m3:1", 0, 0, cap + P.Cap - P.NutDepth, a, false, 0);
        Put("link_2", 0, 0, back2, a, true, 0);
        Put("screw_m3x30", 0, 0, back2 - floor + 30, a, true, 0);
        Put("bearing_608:joint2", jx, jy, seat2, a, true, 0);
        Put("axle_short", jx, jy, back3, b, false, 0);
        Put("cap:2", jx, jy, seat2, b, false, 0);
        Put("nut_m3:2", jx, jy, seat2 + P.Cap - P.NutDepth, b, false, 0);
        Put("link_3", jx, jy, back3, b, true, pin);
        Put("screw_m3x20", jx, jy, back3 - floor + 20, b, true, 0);
        for (int i = 1; i <= MaxWeights; i++) Put("bearing_608:w" + i, 0, 0, seat2 - (i - 1) * P.Width, a, true, N("cw_arm"));
        Put("bearing_608:tail", jx, jy, back3 - N("lip"), b, true, pin + N("link3_half"));
        Put("bearing_608:head", jx, jy, back3 - N("lip"), b, true, pin - N("link3_half"));
    }

    // Put the part's point (pin, 0, 0) at (x, y, z), turned by `deg` about the axis. Flipped
    // parts have their +Z facing the viewer.
    static void Put(string name, double x, double y, double z, double deg, bool flip, double pin)
    {
        if (placed[name].IsSuppressed()) return;
        double c = Math.Cos(deg * Math.PI / 180), s = Math.Sin(deg * Math.PI / 180), f = flip ? -1 : 1;
        double[] t = { c, s, 0, -f * s, f * c, 0, 0, 0, f,
                       (x - pin * c) * mm, (y - pin * s) * mm, z * mm, 1, 0, 0, 0 };
        placed[name].Transform2 = (MathTransform)maths.CreateTransform(t);
    }

    static int Clashes()
    {
        IInterferenceDetectionMgr m = ((IAssemblyDoc)asm).InterferenceDetectionManager;
        m.TreatCoincidenceAsInterference = false;
        object[] found = m.GetInterferences() as object[];
        int n = 0;
        if (found != null)
            foreach (IInterference i in found)
            {
                if (i.Volume * 1e9 < 0.01) continue;
                n++;
                List<string> who = new List<string>();
                foreach (IComponent2 c in (object[])i.Components) who.Add(c.Name2);
                log.Add(string.Format("  clash: {0} {1:0.00} mm3", string.Join(" / ", who.ToArray()), i.Volume * 1e9));
            }
        m.Done();
        return n;
    }
}
