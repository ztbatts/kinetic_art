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
    // Link 2 is a rail, wide at the front. Link 3 (the carriage) rides on the front and its
    // lips hook behind the 45 degree slopes, so it can slide but not lift off, turn or tip.
    public const double Rail = 8, RailFront = 13, RailBack = 9.5, SlopeLo = 3, SlopeHi = 6.5;
    public const double RackY = 6.5, RackWide = 4, RackFloor = 5, RackPitch = 5.9;  // rack's middle, width, seat and pitch line
    public const double Depth = 14.8;     // carriage's front face to the rail's
    public const double Ride = 0.2;       // gap between the carriage and the rail's face
    public const double Shaft = 7;        // motor shaft to the rail's face
    public const double Lid = 2;
}

public static partial class Build
{
    static ISldWorks app;
    static IModelDoc2 doc;
    static string dir;
    static readonly List<string> log = new List<string>();
    const double mm = 1e-3;
    static readonly string[] Prints = { "fit_test", "axle_long", "axle_short", "spacer_inner", "spacer_outer",
                                        "cap", "link_0", "link_1", "link_2", "link_3", "lid" };
    static readonly string[] Bought = { "bearing_608", "screw_m3x30", "screw_m3x20", "screw_m3x8", "nut_m3", "rack", "pinion", "motor",
                                        "cell", "controller", "driver", "switch" };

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
        app.CommandInProgress = true;  // much faster
        try
        {
            if (mode != "export")
            {
                CloseOurs();
                Evaluate(sizes);
                FitTest(); Axle("axle_long", 2 * P.Width + P.Spacer - 0.5); Axle("axle_short", P.Width - 0.5);
                Ring("spacer_inner", P.Hub, 8.4, P.Spacer); Ring("spacer_outer", 21.8, 19, P.Spacer);
                NutCap(); Link1(); Link2(); Bracket(); Bearing();
                Screw(30); Screw(20); Screw(8); Nut();
                Carriage(); LidPlate(); Motor(); BoughtBlocks();
                Assemble();
                if (mode == "test") Trials();
            }
            if (mode != "test") Export();
        }
        catch (Exception e)
        {
            log.Add("FAILED " + e);
            if (asm != null && asm.GetPathName() == "") app.CloseDoc(asm.GetTitle());  // it would keep our parts open
        }
        finally  // leave the user's settings as they were
        {
            app.SetUserPreferenceDoubleValue(turn, oldTurn);
            app.SetUserPreferenceDoubleValue(gap, oldGap);
            app.SetUserPreferenceIntegerValue(stl, quality);
            app.SetUserPreferenceToggle(ask, oldAsk);
            app.CommandInProgress = false;
        }
        return string.Join("\n", log.ToArray());
    }

    // Our files are about to be replaced, and SolidWorks allows one open file per name.
    static void CloseOurs()
    {
        app.CloseDoc("two_axis_pendulum.SLDASM");
        foreach (string p in Prints) app.CloseDoc(p + ".SLDPRT");
        foreach (string p in Bought) app.CloseDoc(p + ".SLDPRT");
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
    static void Link1()
    {
        New("link_1");
        double t = N("thick"), arm = N("cw_arm"), length = N("link1_length");
        Box("Bar", "-cw_arm", "-bar_half", "link1_length", "bar_half", "0", "thick");
        Disc("Joint 2 boss", "link1_length", "boss", "0", "thick");
        Disc("Counterweight", "-cw_arm", "boss", "0", "cw_height");
        double v = t * ((arm + length) * N("bar") + 2 * EndArea()) + (N("cw_height") - t) * Area(N("boss"));
        v -= Pocket("Joint 2", "link1_length", "pocket_depth", "lead_from");
        v -= Pocket("Counterweight", "-cw_arm", "cw_depth", "cw_lead_from");
        v -= PinHole("Joint 1", "0");
        Finish(v);
    }

    // The sliding mass's rail. Its front face is up, and the rack is glued into the slot.
    static void Link2()
    {
        New("link_2");
        Sketch("Right Plane");
        double[][] section = { new[] { -P.RailBack, 0 }, new[] { P.RailBack, 0 }, new[] { P.RailBack, P.SlopeLo }, new[] { P.RailFront, P.SlopeHi },
                               new[] { P.RailFront, P.Rail }, new[] { -P.RailFront, P.Rail }, new[] { -P.RailFront, P.SlopeHi }, new[] { -P.RailBack, P.SlopeLo } };
        ISketchPoint[] corner = Poly(section, 0);
        for (int i = 0; i < 8; i++) Across(corner[i], S(section[i][0]));
        End("Rail", false, "-link2_half", "link2_length");
        double v = (2 * P.RailBack * P.SlopeLo + (P.RailBack + P.RailFront) * (P.SlopeHi - P.SlopeLo) + 2 * P.RailFront * (P.Rail - P.SlopeHi)) * N("link2_length");
        Box("Rack slot", "-rack_lo", S(-P.RackY - P.RackWide / 2 - 0.05), "rack_hi", S(-P.RackY + P.RackWide / 2 + 0.05), S(P.RackFloor), S(P.Rail - P.RackFloor), true);
        v -= N("rack_length") * (P.RackWide + 0.1) * (P.Rail - P.RackFloor);
        string[] at = { "0", "pin_1", "pin_2", "pin_3" };
        for (int i = 0; i < 4; i++)
        {
            Cut("Pin " + i + " hole", at[i], "screw", "0", "5");
            Cut("Pin " + i + " screw head", at[i], "head", "5", "3");
            v -= Area(N("screw")) * 5 + Area(N("head")) * 3;
        }
        Cut("Stop hole tail", "-stop_at", "2.5", "0", S(P.Rail));
        Cut("Stop hole head", "stop_at", "2.5", "0", S(P.Rail));
        Finish(v - 2 * Area(2.5) * P.Rail);
    }

    // Origin on the pinion's axis; +X along the link, +Y across it. The front face is on
    // the bed and +Z points at the link. Battery at -X, motor and pinion in the middle.
    static void Carriage()
    {
        New("link_3");
        double body = P.Depth - P.Ride, tip = P.Depth + 7.3, wide = P.Depth + P.Rail - P.SlopeHi, narrow = P.Depth + P.Rail - P.SlopeLo, len = N("carriage_length");
        Box("Body", "-carriage_back", "-30.8", "12.65", "carriage_side", "0", S(body));
        double v = len * (N("carriage_side") + 30.8) * body;
        foreach (int side in new[] { -1, 1 })  // the lips that hook round the rail
        {
            string sign = side < 0 ? "-" : "";
            Sketch("Right Plane");
            ISketchPoint[] p = Poly(new[] { new[] { side * 16, body }, new[] { side * N("lip_in"), body }, new[] { side * N("lip_in"), wide },
                                            new[] { side * N("lip_tip"), narrow }, new[] { side * N("lip_tip"), tip }, new[] { side * 16, tip } }, 0);
            Across(p[1], sign + "lip_in"); Across(p[2], sign + "lip_in"); Across(p[3], sign + "lip_tip"); Across(p[4], sign + "lip_tip");
            End(side < 0 ? "Lip left" : "Lip right", false, "-carriage_back", "carriage_length");
            v += len * (16 * (tip - body) - N("lip_in") * (wide - body) - (N("lip_in") + N("lip_tip")) / 2 * (narrow - wide) - N("lip_tip") * (tip - narrow));
        }
        Box("Rack channel", "-carriage_back", "3.9", "12.65", "9.1", "11", S(body - 11), true);
        Box("Encoder bay", "-7.1", "-28.8", "7.1", "-19.6", "0", "13.1", true);
        Box("Motor bay", "-6.15", "-19.6", "6.15", "4.1", "0", "12.8", true);
        Box("Pinion bay", "-5", "4.1", "5", "16.5", "0", "12.8", true);
        Box("Driver bay", "-6.15", "16.5", "6.15", "cell_end", "0", "12.8", true);
        v -= len * 5.2 * (body - 11) + 14.2 * 9.2 * 13.1 + 12.3 * 12.8 * (23.7 + N("driver_room")) + 10 * 12.4 * 12.8 - (10 * 5 + 12.3 * 0.2) * 1.8;
        Sketch("Top Plane"); Circle("-cell_x", "cell_bore", 1, "cell_z");
        End("Battery", true, "-28.8", "cell_room");
        double r = N("cell_r"), z = N("cell_z");
        v -= (r * r * (Math.PI / 2 + Math.Asin(z / r)) + z * Math.Sqrt(r * r - z * z)) * N("cell_room");
        foreach (int y in new[] { -12, 18 })
        {
            Sketch("Front Plane"); Circle("9.4", "2.5", 2, y); End("Lid screw " + y, true, "0", "10");
            v -= Area(2.5) * 10;
        }
        Finish(v);
    }

    // Holds the motor down and carries the controller. Front face on the bed.
    static void LidPlate()
    {
        New("lid");
        Box("Plate", "-8", "-18", "12.65", "22", "0", S(P.Lid));
        Box("Pad", "-5.5", "-16", "5.5", "3", S(P.Lid), "2.6");
        foreach (int y in new[] { -12, 18 })
        { Sketch("Front Plane"); Circle("9.4", S(P.Screw), 2, y); End("Screw " + y, true, "0", S(P.Lid)); }
        Finish(20.65 * 40 * P.Lid + 11 * 19 * 2.6 - 2 * Area(P.Screw) * P.Lid);
    }

    static void Motor()  // Pololu 5161, from its drawing. Shaft along +Z, connector at +Y.
    {
        New("motor");
        Box("Gearbox", "-6", "-5", "6", "5", "-9", "9");
        Box("Can", "-6", "-5", "6", "5", "-24", "15");
        Box("Encoder", "-6.8", "-5", "6.8", "5", "-32.5", "8.5");
        Box("Connector", "-4.8", "5", "4.8", "9", "-29.8", "3.7");
        Disc("Boss", "0", "4", "0", "0.7"); Disc("Shaft", "0", "3", "0.7", "9.3");
        double v = 120 * 24 + 136 * 8.5 + 9.6 * 4 * 3.7 + Area(4) * 0.7 + Area(3) * 9.3;
        density = N("motor_mass") / v * 1e6;
        Finish(v);
    }

    // Toothed parts are drawn to their pitch lines, so they just touch where they mesh.
    static void BoughtBlocks()
    {
        New("rack");  // McMaster 2662N55 cut to length
        Box("Rack", "-rack_lo", S(-P.RackWide / 2), "rack_hi", S(P.RackWide / 2), "0", S(P.RackPitch));
        density = 1410;
        Finish(N("rack_length") * P.RackWide * P.RackPitch);
        New("pinion");  // McMaster 2662N312
        Disc("Teeth", "0", "8", "0", "3"); Disc("Hub", "0", "6", "3", "4"); Cut("Bore", "0", "3", "0", "7");
        double v = Area(8) * 3 + Area(6) * 4 - Area(3) * 7;
        density = N("pinion_mass") / v * 1e6;
        Finish(v);
        New("cell");
        Disc("Cell", "0", "cell_dia", "0", "cell_length");
        v = Area(N("cell_dia")) * N("cell_length");
        density = N("cell_mass") / v * 1e6;
        Finish(v);
        New("controller");  // Seeed XIAO ESP32C3; thickness is a guess that includes the USB socket
        Box("Board", "-8.9", "-10.5", "8.9", "10.5", "0", "4.5");
        density = N("electronics_mass") * 0.75 / (17.8 * 21 * 4.5) * 1e6;
        Finish(17.8 * 21 * 4.5);
        New("driver");  // Pololu 2990, standing on edge
        Box("Board", "-5.1", "0", "5.1", "3", "0", "12.7");
        density = N("electronics_mass") * 0.25 / (10.2 * 3 * 12.7) * 1e6;
        Finish(10.2 * 3 * 12.7);
        New("switch");  // Pololu 2810; where its slider sits is a guess
        Box("Board", "-7.62", "-7.62", "7.62", "7.62", "0", "1.6"); Box("Slider", "-3.5", "4", "3.5", "7", "1.6", "0.94");
        v = 15.24 * 15.24 * 1.6 + 7 * 3 * 0.94;
        density = N("switch_mass") / v * 1e6;
        Finish(v);
    }

    static void Bracket()
    {
        New("link_0");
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

    static void Box(string name, string x0, string y0, string x1, string y1, string from, string depth, bool cut = false)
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
        End(name, cut, from, depth);
    }

    // On the Right plane: the point's distance from the link's centre line follows a variable.
    static void Across(ISketchPoint p, string value)
    {
        doc.SketchManager.AddToDB = false;
        doc.ClearSelection2(true);
        p.Select4(false, null); Origin(true);
        double[] at = At(N(value) / 2, 40, 0);
        object d = Math.Abs(p.X / mm - N(value)) < 1e-6 || Math.Abs(p.X / mm + N(value)) < 1e-6
            ? doc.AddHorizontalDimension2(at[0], at[1], 0) : doc.AddVerticalDimension2(at[0], at[1], 0);
        Drive(d, value);
        doc.ClearSelection2(true);
    }

    static void Origin(bool append)
    { if (!doc.Extension.SelectByID2("Point1@Origin", "EXTSKETCHPOINT", 0, 0, 0, append, 0, null, 0)) throw new Exception("no origin"); }

    // A circle at (x, b): b is y on the Front plane (normal 2) or z on the Top plane (normal 1).
    static void Circle(string x, string dia, int normal, double b) { Circle(x, dia, normal, S(b)); }

    static void Circle(string x, string dia, int normal, string b)
    {
        double[] c = At(N(x), N(b), normal);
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
        if (N(b) == 0) doc.SketchAddConstraints("sgHORIZPOINTS2D");
        doc.ClearSelection2(true);
        centre.Select4(false, null); Origin(true);
        Drive(doc.AddHorizontalDimension2(c[0] / 2, -0.03, 0), x);
        if (!Named(b)) return;
        doc.ClearSelection2(true);
        centre.Select4(false, null); Origin(true);
        Drive(doc.AddVerticalDimension2(-0.04, c[1] / 2, 0), b);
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

    static ISketchPoint[] Poly(double[][] pts, int normal)  // returns the corners
    {
        ISketchPoint[] corners = new ISketchPoint[pts.Length];
        for (int i = 0; i < pts.Length; i++)
        {
            double[] p = At(pts[i][0], pts[i][1], normal);
            double[] n = pts[(i + 1) % pts.Length]; double[] q = At(n[0], n[1], normal);
            ISketchLine line = (ISketchLine)doc.SketchManager.CreateLine(p[0], p[1], 0, q[0], q[1], 0);
            if (line == null) throw new Exception("line");
            corners[i] = (ISketchPoint)line.GetStartPoint2();
        }
        return corners;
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
        value = value.TrimStart('-');  // dimensions are sizes; the direction is already set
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
        double[] rgb = part == "link_0" ? new[] { 0.55, 0.42, 0.32 } : part == "link_1" ? new[] { 0.72, 0.47, 0.30 }
            : part == "link_2" ? new[] { 0.90, 0.75, 0.55 } : part == "rack" ? new[] { 0.85, 0.68, 0.25 }
            : part == "cell" ? new[] { 0.25, 0.50, 0.80 } : part == "controller" || part == "driver" ? new[] { 0.12, 0.42, 0.25 }
            : part == "pinion" ? new[] { 0.95, 0.95, 0.92 } : Array.IndexOf(Prints, part) >= 0 ? new[] { 0.85, 0.48, 0.22 }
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
