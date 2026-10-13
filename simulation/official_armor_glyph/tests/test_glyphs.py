import unittest,pathlib,json,importlib.util,tempfile,xml.etree.ElementTree as E
R=pathlib.Path(__file__).resolve().parents[1];sp=importlib.util.spec_from_file_location('g',R/'source/official_glyphs.py');g=importlib.util.module_from_spec(sp);sp.loader.exec_module(g)
class Tests(unittest.TestCase):
 def test_reference_semantics(self):
  x=json.loads((R/'config/alignments.json').read_text());self.assertEqual(x['numeral3']['glyph_connected_components'],1);self.assertEqual(x['sentry']['glyph_connected_components'],2);self.assertEqual(x['sentry']['contours'],4)
  for a in x.values():self.assertEqual(len(a['hole_centroids_px']),4);self.assertLess(max(a['hole_fit_residual_mm']),.01)
 def test_role_mapping_and_no_material_tuning(self):
  root=E.Element('mujoco');E.SubElement(root,'asset');world=E.SubElement(root,'worldbody')
  for role in ['blue_infantry','red_sentry']:
   for side in ['front','left','back','right']:
    n=f'{role}__visual_{side}';b=E.SubElement(world,'body',name=n);E.SubElement(b,'geom',name=n+'_official_solid_00',mass='0')
    for i in range(64):E.SubElement(b,'geom',material=n+'_paint')
  with tempfile.TemporaryDirectory() as d:
   for n in ['numeral3','sentry']:(pathlib.Path(d)/(n+'.obj')).write_text('# filename-contract test')
   s,m=g.patch_xml(E.tostring(root,encoding='unicode'),d);self.assertEqual(len(m['changed']),8)
   for b in E.fromstring(s).findall('.//body'):
    self.assertEqual(len(b.findall('geom')),2);p=b.findall('geom')[-1];self.assertEqual(p.get('material'),b.get('name')+'_paint');self.assertEqual(p.get('mass'),'0');self.assertEqual(p.get('mesh'),'official_2025_'+('numeral3' if b.get('name').startswith('blue_') else 'sentry'))
   with self.assertRaises(ValueError):g.patch_xml(s,d)
 def test_cad_scale_sensitivity_is_not_metrology(self):
  x=json.loads((R/'config/pixel_registration_sensitivity.json').read_text());self.assertEqual(x['combinations'],256);self.assertIn('NOT',x['model'])
if __name__=='__main__':unittest.main(verbosity=2)
