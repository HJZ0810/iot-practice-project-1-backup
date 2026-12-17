from retrain import *
def release():
 for name in ['off','on']:
  copyfile('first_'+name+'.npz',name+'.npz')
  assert not np.array_equal(load(name)[0][0],load('previous_'+name)[0][0])
 emit()
 verify()
 copyfile('g2_preview.h',P.parent/'main/g2_preview.h')
 print('PASS release models',digest(Path('g2_preview.h').read_bytes()))
if __name__=='__main__':release()
