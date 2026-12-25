import tempfile
from pathlib import Path
import unittest
from mappinglog_review import Scan, analyze, read_mappinglog, render, cell, ray_cells

class MappinglogReviewTests(unittest.TestCase):
    def test_repeated_hits_and_conflicting_crossings(self):
        p=(1.05,.05)
        scans=[Scan(0,(0.,0.),(p,))]
        scans += [Scan(i,(0.,0.),((3.05,.05),)) for i in range(1,5)]
        r=analyze(scans)
        self.assertEqual(r.categories[cell(p,.1)],'conflict')
        self.assertEqual(r.categories[cell((3.05,.05),.1)],'repeated')
        self.assertEqual(set(r.hits),set(r.categories))
        self.assertTrue(render(r).startswith(b'P6\n520 440\n255\n'))
        self.assertEqual(len(render(r)),len(render(r,False)))
    def test_same_second_not_independent(self):
        r=analyze([Scan(.1,(0.,0.),((1.,1.),)),Scan(.8,(0.,0.),((1.,1.),))])
        self.assertEqual(r.categories[cell((1.,1.),.1)],'uncertain')
        self.assertEqual(r.hits[cell((1.,1.),.1)],1)
    def test_ray_endpoint_excluded(self):
        self.assertEqual(list(ray_cells((0,0),(2,0))),[(0,0),(1,0)])
    def test_parse_record_and_no_return(self):
        line='ROBOTLASER70 0 0 0.1 0.1 50 0.01 0 2 1 50 0 0 0 0 0 0 0 0 0 1 rosbag 1\n'
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/'test.mappinglog'
            p.write_text(line)
            scans=read_mappinglog(p)
            self.assertEqual(scans[0].points,((1.,0.),))
            p.write_text('ROBOTLASER70 0 0 0.1\n')
            with self.assertRaises(ValueError): read_mappinglog(p)

if __name__=='__main__': unittest.main()
