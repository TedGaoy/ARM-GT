param(
    [Parameter(Mandatory=$true)][string]$Package,
    [Parameter(Mandatory=$true)][string]$Transforms,
    [Parameter(Mandatory=$true)][string]$Output
)
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Drawing
Add-Type -ReferencedAssemblies System.Drawing.Common,System.Drawing.Primitives,System.Collections,System.Private.Windows.GdiPlus,System.Private.Windows.Core -TypeDefinition @'
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.IO;

public static class ArmPoseRenderer {
    struct P {
        public double X,Y,Z;
        public P(double x,double y,double z) { X=x;Y=y;Z=z; }
    }
    struct T { public P A,B,C; public int Link; }
    static P Apply(float x,float y,float z,double[] r,double[] p) {
        return new P(r[0]*x+r[1]*y+r[2]*z+p[0],
                     r[3]*x+r[4]*y+r[5]*z+p[1],
                     r[6]*x+r[7]*y+r[8]*z+p[2]);
    }
    static P Project(P p,int view) {
        if(view==0) return new P(p.X,p.Z,-p.Y);
        if(view==1) return new P(p.X,p.Y,p.Z);
        if(view==2) return new P(p.Y,p.Z,p.X);
        return new P((p.X-p.Y)*0.7071067812,
                     p.Z*0.8164965809-(p.X+p.Y)*0.4082482905,
                     (p.X+p.Y+p.Z)*0.5773502692);
    }
    static PointF Pixel(P p,double scale,double cx,double cy) {
        return new PointF((float)(cx+p.X*scale),(float)(cy-p.Y*scale));
    }
    public static void Render(string[] files,double[][] rotations,double[][] positions,
                              double[][] joints,string output) {
        var faces = new List<T>();
        for(int link=0;link<files.Length;link++) {
            using(var br=new BinaryReader(File.OpenRead(files[link]))) {
                br.ReadBytes(80); uint n=br.ReadUInt32();
                if(br.BaseStream.Length!=84L+50L*n) throw new Exception("Invalid STL length");
                for(uint k=0;k<n;k++) {
                    br.ReadBytes(12);
                    P a=Apply(br.ReadSingle(),br.ReadSingle(),br.ReadSingle(),rotations[link],positions[link]);
                    P b=Apply(br.ReadSingle(),br.ReadSingle(),br.ReadSingle(),rotations[link],positions[link]);
                    P c=Apply(br.ReadSingle(),br.ReadSingle(),br.ReadSingle(),rotations[link],positions[link]);
                    br.ReadUInt16(); faces.Add(new T { A=a,B=b,C=c,Link=link });
                }
            }
        }
        Color[] colors={Color.FromArgb(146,157,174),Color.FromArgb(82,138,189),
            Color.FromArgb(87,157,129),Color.FromArgb(224,162,80),
            Color.FromArgb(173,126,184),Color.FromArgb(101,166,184),Color.FromArgb(211,116,111)};
        using(var bmp=new Bitmap(1600,1200))
        using(var g=Graphics.FromImage(bmp))
        using(var title=new Font("Segoe UI",19))
        using(var font=new Font("Segoe UI",12))
        using(var small=new Font("Segoe UI",10)) {
            g.Clear(Color.FromArgb(246,248,251));
            g.SmoothingMode=SmoothingMode.AntiAlias;
            g.DrawString("zongzhuang_2 | all six URDF joint angles = 0 rad",title,Brushes.Black,28,18);
            g.DrawString("Model geometry only. Encoder offsets, motor directions and physical gravity are not calibrated.",font,Brushes.DimGray,30,55);
            string[] names={"XZ | side in base frame","XY | top in base frame",
                            "YZ | front in base frame","Isometric | base frame"};
            for(int view=0;view<4;view++) {
                int left=20+(view%2)*790,top=98+(view/2)*525;
                double minx=double.PositiveInfinity,miny=minx,maxx=double.NegativeInfinity,maxy=maxx;
                var projected=new List<T>(faces.Count);
                foreach(var t in faces) {
                    var v=new T { A=Project(t.A,view),B=Project(t.B,view),C=Project(t.C,view),Link=t.Link };
                    projected.Add(v);
                    foreach(var p in new P[]{v.A,v.B,v.C}) {
                        minx=Math.Min(minx,p.X);maxx=Math.Max(maxx,p.X);
                        miny=Math.Min(miny,p.Y);maxy=Math.Max(maxy,p.Y);
                    }
                }
                projected.Sort((a,b)=>(a.A.Z+a.B.Z+a.C.Z).CompareTo(b.A.Z+b.B.Z+b.C.Z));
                g.FillRectangle(Brushes.White,left,top,770,505);
                g.DrawString(names[view],font,Brushes.DimGray,left+16,top+12);
                double scale=Math.Min(690/(maxx-minx),385/(maxy-miny));
                double cx=left+385-(minx+maxx)*scale/2,cy=top+265+(miny+maxy)*scale/2;
                foreach(var t in projected) {
                    double ux=t.B.X-t.A.X,uy=t.B.Y-t.A.Y,uz=t.B.Z-t.A.Z;
                    double vx=t.C.X-t.A.X,vy=t.C.Y-t.A.Y,vz=t.C.Z-t.A.Z;
                    double nx=uy*vz-uz*vy,ny=uz*vx-ux*vz,nz=ux*vy-uy*vx;
                    double length=Math.Sqrt(nx*nx+ny*ny+nz*nz);
                    double shade=length==0 ? 0.6 : 0.48+0.52*Math.Abs((nx*0.2+ny*0.3+nz*0.9327379)/length);
                    var c=colors[t.Link];
                    using(var brush=new SolidBrush(Color.FromArgb((int)(c.R*shade),(int)(c.G*shade),(int)(c.B*shade))))
                        g.FillPolygon(brush,new PointF[]{Pixel(t.A,scale,cx,cy),Pixel(t.B,scale,cx,cy),Pixel(t.C,scale,cx,cy)});
                }
                for(int j=0;j<joints.Length;j++) {
                    var pixel=Pixel(Project(new P(joints[j][0],joints[j][1],joints[j][2]),view),scale,cx,cy);
                    g.FillEllipse(Brushes.White,pixel.X-4,pixel.Y-4,8,8);
                    g.DrawEllipse(Pens.Black,pixel.X-4,pixel.Y-4,8,8);
                    g.DrawString("J"+(j+1),small,Brushes.Black,pixel.X+6,pixel.Y-18);
                }
                g.DrawString("Unit: m | axis labels refer to URDF base_link",small,Brushes.DimGray,left+16,top+477);
            }
            bmp.Save(output,ImageFormat.Png);
        }
    }
}
'@
$pose = Get-Content -LiteralPath $Transforms -Raw | ConvertFrom-Json
$pkg = (Resolve-Path -LiteralPath $Package).Path
$files = [System.Collections.Generic.List[string]]::new()
$rotations = [System.Collections.Generic.List[double[]]]::new()
$positions = [System.Collections.Generic.List[double[]]]::new()
$joints = [System.Collections.Generic.List[double[]]]::new()
foreach ($link in $pose.links) {
    $relative = ($link.mesh -replace '^package://[^/]+/', '') -replace '/', '\'
    $file = (Resolve-Path -LiteralPath (Join-Path $pkg $relative)).Path
    if (-not $file.StartsWith($pkg + '\', [StringComparison]::OrdinalIgnoreCase)) { throw 'Mesh outside package' }
    $files.Add($file)
    $flat = @()
    foreach ($row in $link.rotation) { foreach ($v in $row) { $flat += [double]$v } }
    $rotations.Add([double[]]$flat)
    $positions.Add([double[]]$link.position_m)
}
foreach ($joint in $pose.joints) { $joints.Add([double[]]$joint.origin_m) }
[ArmPoseRenderer]::Render($files.ToArray(),$rotations.ToArray(),$positions.ToArray(),$joints.ToArray(),$Output)
Write-Output $Output
