import sys, os, zipfile, tempfile, json
from xml.sax.saxutils import quoteattr
import cadquery as cq
from OCP.BRepTools import BRepTools
from OCP.TopTools import TopTools_FormatVersion_VERSION_1
from OCP.Message import Message_ProgressRange
sys.argv=[sys.argv[0], sys.argv[1]]
out=sys.argv[1]
# chạy lại script dựng hình để lấy shapes
ns={"__name__":"amr"}
sys.argv=["build_amr.py", out]
exec(open("build_amr.py").read(), ns)
parts, P = ns["parts"], ns["P"]
GROUPS=["Khung","Banh xe","Dong co","LiDAR","Mach dien"]
gname={g:"Nhom_"+g.replace(" ","") for g in GROUPS}

def packed(c):
    r,g,b=[int(round(v*255)) for v in c]
    return (r<<24)|(g<<16)|(b<<8)

def prop_str(name,val):
    return f'<Property name="{name}" type="App::PropertyString"><String value={quoteattr(val)}/></Property>'
PL='<Property name="Placement" type="App::PropertyPlacement"><PropertyPlacement Px="0" Py="0" Pz="0" Q0="0" Q1="0" Q2="0" Q3="1" A="0" Ox="0" Oy="0" Oz="1"/></Property>'

tmp=tempfile.mkdtemp()
objs=[]; data=[]; gui=[]; files={}
oid=1
for g in GROUPS:
    members=[n for n,_,_,_,gg in parts if gg==g]
    objs.append(f'<Object type="App::DocumentObjectGroup" name="{gname[g]}" id="{oid}"/>'); oid+=1
    links="".join(f'<Link value="{m}"/>' for m in members)
    data.append(f'<Object name="{gname[g]}"><Properties Count="2" TransientCount="0">{prop_str("Label",g)}'
                f'<Property name="Group" type="App::PropertyLinkList"><LinkList count="{len(members)}">{links}</LinkList></Property>'
                f'</Properties></Object>')
    gui.append(f'<ViewProvider name="{gname[g]}" expanded="1"><Properties Count="1" TransientCount="0">'
               f'<Property name="Visibility" type="App::PropertyBool" status="1"><Bool value="true"/></Property></Properties></ViewProvider>')
for i,(n,label,wp,col,g) in enumerate(parts):
    shp = wp.val() if len(wp.vals())==1 else cq.Compound.makeCompound(wp.vals())
    fn=f"PartShape{i}.brp"
    path=os.path.join(tmp,fn)
    ok=BRepTools.Write_s(shp.wrapped, path, False, False, TopTools_FormatVersion_VERSION_1, Message_ProgressRange())
    assert ok, n
    files[fn]=path
    objs.append(f'<Object type="Part::Feature" name="{n}" id="{oid}"/>'); oid+=1
    data.append(f'<Object name="{n}"><Properties Count="3" TransientCount="0">{prop_str("Label",label)}{PL}'
                f'<Property name="Shape" type="Part::PropertyPartShape"><Part file="{fn}"/></Property></Properties></Object>')
    gui.append(f'<ViewProvider name="{n}" expanded="0"><Properties Count="2" TransientCount="0">'
               f'<Property name="ShapeColor" type="App::PropertyColor" status="1"><PropertyColor value="{packed(col)}"/></Property>'
               f'<Property name="Visibility" type="App::PropertyBool" status="1"><Bool value="true"/></Property></Properties></ViewProvider>')

comment=("Dung lai tu anh. Kich thuoc uoc luong (mm): banh D%g rong %g, tam 2 banh %g; "
         "X = phia truoc, Y = trai, Z = len; goc toa do = mat dat duoi tam truc banh.")%(P["wheel_d"],P["wheel_w"],2*ns["wy"])
doc=f'''<?xml version='1.0' encoding='utf-8'?>
<!--
 FreeCAD Document, see https://www.freecad.org for more information...
-->
<Document SchemaVersion="4" ProgramVersion="0.21.2" FileVersion="1">
    <Properties Count="3" TransientCount="0">
        {prop_str("Label","AMR_2WD_LDS006")}
        {prop_str("Comment",comment)}
        {prop_str("CreatedBy","")}
    </Properties>
    <Objects Count="{len(objs)}">
        {"".join(objs)}
    </Objects>
    <ObjectData Count="{len(data)}">
        {"".join(data)}
    </ObjectData>
</Document>
'''
guidoc=f'''<?xml version='1.0' encoding='utf-8'?>
<Document SchemaVersion="1" HasExpansion="1">
    <ViewProviderData Count="{len(gui)}">
        {"".join(gui)}
    </ViewProviderData>
    <Camera settings=""/>
</Document>
'''
dst=os.path.join(out,"AMR_2WD_LDS006.FCStd")
with zipfile.ZipFile(dst,"w",zipfile.ZIP_DEFLATED) as z:
    z.writestr("Document.xml",doc)
    z.writestr("GuiDocument.xml",guidoc)
    for fn,p in files.items(): z.write(p,fn)
    from PIL import Image
    im=Image.open(os.path.join(out,"preview.png")).crop((150,60,620,470)); im.thumbnail((256,256))
    import io; b=io.BytesIO(); im.save(b,"PNG"); z.writestr("thumbnails/Thumbnail.png",b.getvalue())
print(dst, os.path.getsize(dst))
