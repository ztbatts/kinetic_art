// Puts the parts together with mates and equations, checks it, and saves pictures.
// World: joint 1 at the origin, +Y up, and z = 0 is the bracket's front face. The links
// hang in front of it, at negative z. Two joints turn and the carriage slides; everything
// else is locked to the part it is fastened to.
using System;
using System.Collections.Generic;
using System.IO;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

public static partial class Build
{
    const int MaxWeights = 7;
    const double PoseA = -65, PoseB = -20;  // default angles of links 1 and 2 from +X
    static readonly string[] Riders = { "motor", "pinion", "lid", "controller", "driver", "switch", "screw_m3x8:lid1", "screw_m3x8:lid2" };
    const string SlideMate = "Slide carriage along link_2";
    static IMathUtility maths;
    static IModelDoc2 asm;
    static readonly Dictionary<string, IModelDoc2> parts = new Dictionary<string, IModelDoc2>();
    static readonly Dictionary<string, IComponent2> placed = new Dictionary<string, IComponent2>();
    static int badMates;

    static void Assemble()
    {
        maths = (IMathUtility)app.GetMathUtility();
        int err = 0, warn = 0;
        foreach (string p in new[] { "link_0", "bearing_608", "spacer_inner", "spacer_outer", "axle_long", "axle_short",
                                     "cap", "link_1", "link_2", "screw_m3x30", "screw_m3x20", "nut_m3",
                                     "screw_m3x8", "rack", "link_3", "lid", "motor", "pinion", "cell", "controller", "driver", "switch" })
        {
            parts[p] = (IModelDoc2)app.OpenDoc6(Path.Combine(dir, p + ".SLDPRT"), 1, 1, "", ref err, ref warn);
            if (parts[p] == null) throw new Exception("cannot open " + p + " " + err);
        }
        doc = asm = (IModelDoc2)app.NewDocument(app.GetUserPreferenceStringValue(
            (int)swUserPreferenceStringValue_e.swDefaultTemplateAssembly), 0, 0, 0);
        if (asm == null) throw new Exception("no assembly template");
        List<string> all = new List<string> { "link_0", "bearing_608:front", "bearing_608:rear", "bearing_608:joint2",
            "spacer_inner", "spacer_outer", "axle_long", "cap:1", "screw_m3x30", "nut_m3:1", "link_1", "axle_short", "cap:2",
            "link_2", "screw_m3x20", "nut_m3:2", "rack", "screw_m3x8:tail", "screw_m3x8:head", "link_3", "cell" };
        all.AddRange(Riders);
        for (int i = 1; i <= MaxWeights; i++) all.Add("bearing_608:w" + i);
        foreach (string p in all)
        {
            placed[p] = ((IAssemblyDoc)asm).AddComponent5(Path.Combine(dir, p.Split(':')[0] + ".SLDPRT"), 0, "", false, "", 0, 0, 0);
            if (placed[p] == null) throw new Exception("cannot add " + p);
        }
        asm.ClearSelection2(true);
        foreach (string p in all) if (p != "link_0") placed[p].Select4(true, null, false);
        ((IAssemblyDoc)asm).UnfixComponent();
        Pose(PoseA, PoseB, Middle());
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
        double thick = N("thick"), pocketR = N("pocket") / 2, floor = N("screw_depth"), pin = 0;
        double l2 = N("link1_length"), cw = -N("cw_arm");

        // Bearings and spacers, held by the bracket
        Stack("bearing_608:front", 11, "link_0", new[] { pocketR, 0, 6 }, "link_0", new[] { 9.5, 0, P.HouseLip }, 9.5);
        Stack("spacer_inner", 5.5, "link_0", new[] { pocketR, 0, 6 }, "bearing_608:front", new[] { 5.0, 0, P.Width }, 5);
        Stack("spacer_outer", 10.9, "link_0", new[] { pocketR, 0, 6 }, "bearing_608:front", new[] { 10.0, 0, P.Width }, 10);
        Stack("bearing_608:rear", 11, "link_0", new[] { pocketR, 0, 6 }, "spacer_outer", new[] { 10.0, 0, P.Spacer }, 10);

        // Joint 1: the axle turns in the bracket (free), and carries link 1
        Round("axle_long", new[] { N("pin_dia") / 2, 0, 10 }, "link_0", new[] { pocketR, 0, 6 }, false);
        Flat("axle_long", new[] { 5.0, 0, P.Flange }, "bearing_608:front", new[] { 5.0, 0, 0 });
        Round("link_1", new[] { P.Screw / 2, 0, 2 }, "axle_long", new[] { P.Screw / 2, 0, 5 }, true);
        Flat("link_1", new[] { 5.0, 0, 0 }, "axle_long", new[] { 5.0, 0, 0 });
        Fasten("axle_long", "cap:1", "bearing_608:rear", "screw_m3x30", "nut_m3:1", "link_1", 0, floor, 30);

        // Joint 2: a bearing in link 1, and an axle turning in it (free) that carries link 2
        Stack("bearing_608:joint2", 11, "link_1", new[] { l2 + pocketR, 0, 4 }, "link_1", new[] { l2 + 9.5, 0, N("lip") }, 9.5);
        Round("axle_short", new[] { N("pin_dia") / 2, 0, 6 }, "bearing_608:joint2", new[] { 11.0, 0, 3 }, false);
        Flat("axle_short", new[] { 5.0, 0, P.Flange }, "bearing_608:joint2", new[] { 5.0, 0, P.Width });
        Round("link_2", new[] { pin + P.Screw / 2, 0, 2 }, "axle_short", new[] { P.Screw / 2, 0, 5 }, true);
        Flat("link_2", new[] { pin + 5, 0, 0 }, "axle_short", new[] { 5.0, 0, 0 });
        Fasten("axle_short", "cap:2", "bearing_608:joint2", "screw_m3x20", "nut_m3:2", "link_2", pin, 5, 20);

        // Spare bearings as weights. Equations suppress the ones not in use.
        string under = "link_1";
        double[] seat = { cw - 9.5, 0, N("lip") };
        for (int i = 1; i <= MaxWeights; i++)
        {
            string w = "bearing_608:w" + i;
            Stack(w, 11, "link_1", new[] { cw - pocketR, 0, 4 }, under, seat, 9.5);
            under = w; seat = new[] { 9.5, 0, P.Width };
        }

        // Link 2's rack and stop screws
        double lo = -N("rack_lo"), side = P.RackWide / 2, stop = N("stop_at");
        Flat("rack", new[] { 0.0, 0, 0 }, "link_2", new[] { 0.0, -P.RackY, P.RackFloor });
        Flat("rack", new[] { lo, 0, 4 }, "link_2", new[] { lo, -P.RackY, 6.5 }, 0);
        Flat("rack", new[] { 0, side, 4 }, "link_2", new[] { 0, side - P.RackY + 0.05, 6.5 }, 1, 0.05);
        foreach (int s in new[] { -1, 1 })
        {
            string name = "screw_m3x8:" + (s < 0 ? "tail" : "head");
            Round(name, new[] { 1.5, 0, 4 }, "link_2", new[] { s * stop + 1.25, 0, 4 }, true);
            Flat(name, new[] { 2.4, 0, 8 }, "link_2", new[] { s * stop + 2.4, 0, P.Rail });
        }

        // The carriage slides along link 2 between the stops, and carries the rest
        Planes("link_3", "link_2", "Top Plane", "Centre carriage across link_2");
        Flat("link_3", new[] { 9.0, -9.3, P.Depth - P.Ride }, "link_2", new[] { 40.0, 9.3, P.Rail }, 2, P.Ride);
        // The rack ends where the pinion bay's wall, 5 mm behind the pinion, sits at the tail stop
        Mate(swMateType_e.swMateDISTANCE, FaceAt("rack", new[] { lo, 0, 4 }, false, 0), FaceAt("link_3", new[] { -5.0, 10, 6 }, false, 0),
            SlideMate, false, N("travel") / 2, N("travel"), 0, true);
        Round("cell", new[] { N("cell_dia") / 2, 0, 20 }, "link_3", new[] { -N("cell_x"), 0, N("cell_z") + N("cell_r") }, true);
        Flat("cell", new[] { 0.0, 0, 0 }, "link_3", new[] { -N("cell_x"), -28.8, N("cell_z") }, 1);
        foreach (string r in Riders)
            Mate(swMateType_e.swMateLOCK, placed[r], placed["link_3"], "Fix " + r.Replace(':', ' ') + " to carriage", false, 0, 0, 0);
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
    {
        Mate(swMateType_e.swMateCONCENTRIC, FaceAt(a, pa, true, 0), FaceAt(b, pb, true, 0),
            "Centre " + a.Replace(':', ' ') + " in " + b.Replace(':', ' '), locked, 0, 0, 0);
    }

    // Flat faces square to `axis` in both parts, touching or `gap` apart.
    static void Flat(string a, double[] pa, string b, double[] pb, int axis = 2, double gap = 0)
    {
        // The carriage's axes run along link 2's, so one axis number does for both
        Mate(gap > 0 ? swMateType_e.swMateDISTANCE : swMateType_e.swMateCOINCIDENT, FaceAt(a, pa, false, a == "cell" ? 2 : axis),
            FaceAt(b, pb, false, axis), "Seat " + a.Replace(':', ' ') + " in " + b.Replace(':', ' ') + (axis == 2 ? "" : axis == 0 ? " (end)" : " (side)"),
            false, gap, gap, gap);
    }

    static void Planes(string a, string b, string plane, string name)
    { Mate(swMateType_e.swMateCOINCIDENT, placed[a].FeatureByName(plane), placed[b].FeatureByName(plane), name, false, 0, 0, 0); }

    static bool Pick(object what, SelectData mark)
    {
        if (what is IComponent2) return ((IComponent2)what).Select4(true, mark, false);
        if (what is IFeature) return ((IFeature)what).Select2(true, 1);
        return ((IEntity)what).Select4(true, mark);
    }

    // Distances in mm; different upper and lower ones leave the distance free between them.
    static void Mate(swMateType_e type, object a, object b, string name, bool locked, double gap, double upper, double lower, bool flip = false)
    {
        asm.ClearSelection2(true);
        ISelectionMgr sm = (ISelectionMgr)asm.SelectionManager;
        SelectData mark = sm.CreateSelectData();
        mark.Mark = 1;
        if (!Pick(a, mark) || !Pick(b, mark)) throw new Exception("cannot select for " + name);
        int error;
        object made = ((IAssemblyDoc)asm).AddMate5((int)type, (int)swMateAlign_e.swMateAlignCLOSEST, flip, gap * mm, upper * mm, lower * mm, 0, 0, 0, 0, 0,
            false, locked, 0, out error);
        if (made == null || error != (int)swAddMateError_e.swAddMateError_NoError)
        { badMates++; log.Add("  mate " + name + " " + type + ": " + (swAddMateError_e)error); return; }
        ((IFeature)made).Name = name;
    }

    static object FaceAt(string name, double[] at, bool round, int axis)
    {
        IPartDoc p = (IPartDoc)parts[name.Split(':')[0]];
        foreach (IBody2 body in (object[])p.GetBodies2((int)swBodyType_e.swSolidBody, false))
            foreach (IFace2 face in (object[])body.GetFaces())
            {
                ISurface s = (ISurface)face.GetSurface();
                if (round ? !s.IsCylinder() : !s.IsPlane()) continue;
                if (!round && Math.Abs(Math.Abs(((double[])face.Normal)[axis]) - 1) > 1e-6) continue;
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
        double r = a * Math.PI / 180, l2 = N("link1_length"), worst = 0;
        double[] j = T("bearing_608:joint2"), one = T("link_1");
        worst = Math.Max(Math.Abs(j[9] / mm - l2 * Math.Cos(r)), Math.Abs(j[10] / mm - l2 * Math.Sin(r)));
        worst = Math.Max(worst, Math.Max(Math.Abs(one[9]), Math.Abs(one[10])) / mm);
        double turn = Math.Max(Math.Abs(Angle("link_1") - a), Math.Abs(Angle("link_2") - b));
        int weights = 0;
        for (int i = 1; i <= MaxWeights; i++) if (!placed["bearing_608:w" + i].IsSuppressed()) weights++;

        // Independent of the balance equations: SolidWorks' own mass and centre of link 1.
        int status;
        double[] m = (double[])parts["link_1"].Extension.GetMassProperties2(1, out status, false);
        double[] m3 = (double[])parts["link_2"].Extension.GetMassProperties2(1, out status, false);
        double onLink2 = m3[5] * 1e3;
        foreach (string p in placed.Keys)
            if (p == "rack" || p == "link_3" || p == "cell" || p.StartsWith("screw_m3x8") || Array.IndexOf(Riders, p) >= 0)
                onLink2 += p == "cell" ? N("cell_mass") : ((double[])parts[p.Split(':')[0]].Extension.GetMassProperties2(1, out status, false))[5] * 1e3;
        double net = m[0] * m[5] * 1e6 + (N("joint2_mass") + onLink2) * l2
                     - weights * N("bearing_mass") * N("cw_arm");
        double loaded = N("loaded_moment");
        log.Add(string.Format("{0}: position error {1:0.0000} mm, {2:0.0000} deg; {3} clashes; {4} weights; arm {5:0.0} mm; "
            + "balance {6:0.00000} (asked {7}); link 2 {8:0.00} g + load = {9:0.00} g; travel {10:0.0} mm, bed {11:0}", what, worst, turn, Clashes(), weights, N("cw_arm"),
            1 - net / loaded, N("counterbalance"), m3[5] * 1e3, onLink2, N("travel"), N("bed_need")));
    }

    static void Trials()
    {
        // Both joints turn, and nothing else moves
        int clashes = 0, poses = 0; double worst = 0, off = 0;
        foreach (double a in new double[] { -90, -50, 0, 60, 90 })
            foreach (double b in new double[] { 0, 90, 180, 270 })
            {
                double slide = Middle() + (poses % 3 - 1) * N("travel") / 2;  // one stop, the middle, the other stop
                Pose(a, a + b, slide);
                asm.EditRebuild3();
                double r = a * Math.PI / 180; double[] j = T("bearing_608:joint2");
                worst = Math.Max(worst, Math.Abs(j[9] / mm - N("link1_length") * Math.Cos(r)) + Math.Abs(j[10] / mm - N("link1_length") * Math.Sin(r)));
                worst = Math.Max(worst, Math.Abs(Math.Sin((Angle("link_2") - a - b) * Math.PI / 180)));
                off = Math.Max(off, Math.Abs(Slide() - slide));
                clashes += Clashes(); poses++;
            }
        log.Add(string.Format("{0} poses: {1} clashes, worst joint error {2:0.0000}, worst slide error {3:0.0000}", poses, clashes, worst, off));
        Pose(PoseA, PoseB, Middle()); asm.EditRebuild3();
        foreach (string c in placed.Keys)  // 3 = fully constrained, 2 = can still move
            if (!placed[c].IsSuppressed() && c != "link_0") log.Add("  " + c + " constraint status " + placed[c].GetConstrainedStatus());
        double[] was = T("link_1");
        Nudge("link_1", 10, 0, 0); Nudge("link_1", 0, 0, 10);
        double[] now = T("link_1");
        log.Add(string.Format("link 1 pulled 10 mm off its joint returns to within {0:0.0000} mm", Math.Max(Math.Abs(now[9] - was[9]), Math.Abs(now[11] - was[11])) / mm));

        foreach (double at in new[] { 0, N("travel"), N("travel") + 1 })  // the last is past a stop
        {
            bool moved = SlideTo(at); asm.EditRebuild3();
            log.Add(string.Format("carriage asked to go {0:0.0} mm from the tail stop: {1}, now {2:0.0} mm", at, moved ? "yes" : "refused", Slide() - Middle() + N("travel") / 2));
        }
        Pose(PoseA, PoseB, Middle()); asm.EditRebuild3();

        // Other sizes, changed the way a user would
        Set("counterbalance", 1); Report("counterbalance 1", Angle("link_1"), Angle("link_2"));
        Set("counterbalance", 0.5); Report("counterbalance 0.5", Angle("link_1"), Angle("link_2"));
        Set("counterbalance", 0.9); Set("cw_bearings", 6); Set("link1_length", 110); Report("110 mm, 6 weights", Angle("link_1"), Angle("link_2"));
        Set("link2_length", 170); Set("cell_length", 60); Set("cell_dia", 15); Set("thick", 10); Report("longer link 2, bigger cell, thicker link 1", Angle("link_1"), Angle("link_2"));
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
    static void Pose(double a, double b, double slide)
    {
        double back2 = P.HouseLip - P.Flange, front2 = back2 - N("thick"), back3 = front2 - P.Flange - (N("lip") + P.Width - N("thick"));
        double seat2 = back2 - N("lip"), pin = 0, floor = N("screw_depth"), h = P.HouseLip;
        double jx = N("link1_length") * Math.Cos(a * Math.PI / 180), jy = N("link1_length") * Math.Sin(a * Math.PI / 180);
        Put("link_0", 0, 0, 0, 0, false, 0);
        Put("bearing_608:front", 0, 0, h, 0, false, 0);
        Put("spacer_inner", 0, 0, h + P.Width, 0, false, 0);
        Put("spacer_outer", 0, 0, h + P.Width, 0, false, 0);
        Put("bearing_608:rear", 0, 0, h + P.Width + P.Spacer, 0, false, 0);
        double cap = h + 2 * P.Width + P.Spacer;
        Put("axle_long", 0, 0, back2, a, false, 0);
        Put("cap:1", 0, 0, cap, a, false, 0);
        Put("nut_m3:1", 0, 0, cap + P.Cap - P.NutDepth, a, false, 0);
        Put("link_1", 0, 0, back2, a, true, 0);
        Put("screw_m3x30", 0, 0, back2 - floor + 30, a, true, 0);
        Put("bearing_608:joint2", jx, jy, seat2, a, true, 0);
        Put("axle_short", jx, jy, back3, b, false, 0);
        Put("cap:2", jx, jy, seat2, b, false, 0);
        Put("nut_m3:2", jx, jy, seat2 + P.Cap - P.NutDepth, b, false, 0);
        Put("link_2", jx, jy, back3, b, true, pin);
        Put("screw_m3x20", jx, jy, back3 - 5 + 20, b, true, 0);
        for (int i = 1; i <= MaxWeights; i++) Put("bearing_608:w" + i, 0, 0, seat2 - (i - 1) * P.Width, a, true, N("cw_arm"));
        On("rack", "link_2", 0, -P.RackY, P.RackFloor, 1, 2);
        On("screw_m3x8:tail", "link_2", -N("stop_at"), 0, 0, 1, 2);
        On("screw_m3x8:head", "link_2", N("stop_at"), 0, 0, 1, 2);
        On("link_3", "link_2", slide, 0, P.Rail + P.Depth, -1, 2);
        SlideTo(slide - Middle() + N("travel") / 2);
        On("cell", "link_3", -N("cell_x"), -28.8, N("cell_z"), 1, 1);
        On("motor", "link_3", 0, 4, P.Depth - P.Shaft, 1, 1);
        On("pinion", "link_3", 0, P.RackY - 1.5, P.Depth - P.Shaft, 1, 1);
        On("lid", "link_3", 0, 0, -P.Lid, 1, 2);
        On("controller", "link_3", 0.9, 3, -P.Lid - 4.5, 1, 2);
        On("driver", "link_3", 0, 21, 0.05, 1, 2);
        On("switch", "link_3", -6, -30.8, 7.62, -1, 1);  // on the side that stays put when the battery changes
        On("screw_m3x8:lid1", "link_3", 9.4, -12, 8 - P.Lid, -1, 2);
        On("screw_m3x8:lid2", "link_3", 9.4, 18, 8 - P.Lid, -1, 2);
    }

    static bool SlideTo(double fromTail)  // the mate also holds the carriage's place
    {
        IDimension d = (IDimension)asm.Parameter("D1@" + SlideMate);
        return d != null && d.SetSystemValue3(fromTail * mm, (int)swSetValueInConfiguration_e.swSetValue_InThisConfiguration, null) == 0;
    }

    // Where the pinion sits along link 2, from link 2's middle
    static double Middle() { return (N("carriage_back") - 12.65) / 2; }
    static double Slide()
    {
        double[] c = T("link_3"), l = T("link_2");
        return ((c[9] - l[9]) * l[0] + (c[10] - l[10]) * l[1] + (c[11] - l[11]) * l[2]) / mm;
    }

    // Put a part on another at (x, y, z) there. Its X stays along the other's X; its Z goes
    // along the other's `up` axis (2 = Z, or 1 = Y), reversed if `way` is -1.
    static void On(string name, string host, double x, double y, double z, int way, int up)
    {
        double[] h = T(host), at = { x * mm, y * mm, z * mm }, t = new double[16];
        double[][] local = up == 2 ? new[] { new double[] { 1, 0, 0 }, new double[] { 0, way, 0 }, new double[] { 0, 0, way } }
                                   : new[] { new double[] { 1, 0, 0 }, new double[] { 0, 0, -way }, new double[] { 0, way, 0 } };
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            {
                for (int k = 0; k < 3; k++) t[3 * i + j] += local[i][k] * h[3 * k + j];
                t[9 + i] += at[j] * h[3 * j + i];
            }
        for (int i = 0; i < 3; i++) t[9 + i] += h[9 + i];
        t[12] = 1;
        placed[name].Transform2 = (MathTransform)maths.CreateTransform(t);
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
                List<string> who = new List<string>();
                foreach (IComponent2 c in (object[])i.Components) who.Add(c.Name2);
                if (string.Join("", who.ToArray()).Contains("screw_m3x8")) continue;  // threads cut into the plastic
                n++;
                log.Add(string.Format("  clash: {0} {1:0.00} mm3", string.Join(" / ", who.ToArray()), i.Volume * 1e9));
            }
        m.Done();
        return n;
    }
}
