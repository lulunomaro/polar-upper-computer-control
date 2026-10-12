import importlib.util,json,pathlib,tempfile,unittest,xml.etree.ElementTree as E
R=pathlib.Path(__file__).resolve().parents[1];spec=importlib.util.spec_from_file_location('shape',R/'source/am02_official_shape.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class Tests(unittest.TestCase):
 def test_dimensions_are_mechanical_not_annotation(self):
  x=json.loads((R/'semantic_dimensions.json').read_text());self.assertAlmostEqual(x['old_minus_official_front_mm'],7.7,places=5);self.assertAlmostEqual(x['plate_width_mm'],135);self.assertAlmostEqual(x['plate_height_mm'],125)
  self.assertIn('not',x['interpretation']);self.assertAlmostEqual(x['lenses'][0]['front_face_bbox_height_mm'],53.7221651,places=5)
 def test_patch_is_visual_only_and_all_eight(self):
  root=E.Element('mujoco');E.SubElement(root,'asset');w=E.SubElement(root,'worldbody');original={}
  for actor in ('red_sentry','blue_infantry'):
   for side in ('front','left','back','right'):
    n=f'{actor}__visual_{side}';b=E.SubElement(w,'body',name=n,quat='1 0 0 0',pos='1 2 3');g=E.SubElement(b,'geom',name=f'{actor}__armor_{side}',type='box',size='.0015 .0675 .0625',mass='.05',rgba='0 0 0 0');original[n]=E.tostring(g)
    for i in range(64):E.SubElement(b,'geom',type='mesh',material=n+'_paint',mesh=f'generic{i}')
    E.SubElement(b,'geom',type='capsule',size='.0025')
  with tempfile.TemporaryDirectory() as d:
   for i in range(16):(pathlib.Path(d)/f'solid_{i:02}.obj').write_text('# synthetic path test only')
   patched,meta=m.patch_xml(E.tostring(root,encoding='unicode'),d);r=E.fromstring(patched)
   self.assertEqual(len(meta['changed_bodies']),8)
   for b in r.findall('.//body'):
    self.assertEqual(b.get('pos'),'1 2 3');self.assertEqual(len(b.findall('geom')),81)
    self.assertEqual(E.tostring(b.find('geom')),original[b.get('name')])
    for g in b.findall('geom')[-16:]:self.assertEqual(g.get('mass'),'0');self.assertEqual(g.get('contype'),'0');self.assertEqual(g.get('conaffinity'),'0')
   with self.assertRaises(ValueError):m.patch_xml(patched,d)
 def test_no_private_assets_in_source_allowlist(self):
  self.assertEqual(json.loads((R/'config/shape_registration.json').read_text())['cad_sha256'],m.CAD_SHA256)
if __name__=='__main__':unittest.main(verbosity=2)
